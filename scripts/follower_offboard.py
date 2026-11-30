#!/usr/bin/env python3
"""
팔로워 드론 Offboard 제어 스크립트 (px4_drone_N 컨테이너 내부 실행)

역할:
  - /swarm/setpoint/drone_{id} 토픽을 구독해 리더로부터 목표 위치 수신
  - 수신된 setpoint를 /px4_{id}/fmu/in/trajectory_setpoint 으로 자신의 PX4에 전달
  - ARM / Offboard 모드 전환 및 OffboardControlMode 하트비트 유지

PX4 네임스페이스 규칙 (rcS 기준):
  - instance 0 : 네임스페이스 없음 → /fmu/in/...  (리더 사용)
  - instance N≥1: 네임스페이스 px4_N → /px4_N/fmu/in/...  (팔로워 사용)
  MAV_SYS_ID = instance + 1 이므로 target_system = drone_id + 1

사용법 (컨테이너 내부):
  python3 /px4_project/scripts/follower_offboard.py --id 1
  python3 /px4_project/scripts/follower_offboard.py --id 2
"""

import argparse
import sys
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleStatus,
)


class FollowerNode(Node):

    CMD_ARM      = 10   # ARM 명령을 보낼 카운터 값
    CMD_OFFBOARD = 12   # Offboard 전환 명령을 보낼 카운터 값

    def __init__(self, drone_id: int, takeoff_height: float,
                 done_event: threading.Event):
        super().__init__(f"follower_offboard_{drone_id}")

        self.drone_id       = drone_id
        self.takeoff_height = takeoff_height
        self.done_event     = done_event

        self.setpoint_counter = 0
        self._latest_setpoint: TrajectorySetpoint | None = None
        self.status = VehicleStatus()
        self._landing = False
        self._landing_lock = threading.Lock()
        self._started = False   # 리더 setpoint 수신 전까지 ARM 하지 않음

        # PX4 네임스페이스: instance N≥1 → "px4_N/"
        ns = f"/px4_{drone_id}"

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ── 자신의 PX4 제어 퍼블리셔 (네임스페이스 적용) ─────────────────────
        self.offboard_pub = self.create_publisher(
            OffboardControlMode, f"{ns}/fmu/in/offboard_control_mode", qos)
        self.setpoint_pub = self.create_publisher(
            TrajectorySetpoint, f"{ns}/fmu/in/trajectory_setpoint", qos)
        self.command_pub  = self.create_publisher(
            VehicleCommand, f"{ns}/fmu/in/vehicle_command", qos)

        # ── 자신의 PX4 상태 구독 (네임스페이스 적용) ──────────────────────────
        self.create_subscription(
            VehicleStatus, f"{ns}/fmu/out/vehicle_status_v2", self._status_cb, qos)

        # ── 리더로부터 목표 위치 수신 ─────────────────────────────────────────
        swarm_topic = f"/swarm/setpoint/drone_{drone_id}"
        self.create_subscription(
            TrajectorySetpoint, swarm_topic, self._setpoint_cb, qos)

        # ── 리더로부터 착륙 명령 수신 ─────────────────────────────────────────
        self.create_subscription(
            VehicleCommand, "/swarm/land", self._land_cb, qos)

        self.get_logger().info(
            f"[팔로워 {drone_id}] 초기화 완료"
            f" | PX4 토픽: {ns}/fmu/in/..."
            f" | 리더 토픽: {swarm_topic}"
            f" | target_system={drone_id + 1}")

        self.create_timer(0.1, self._timer_cb)

    # ── 콜백 ──────────────────────────────────────────────────────────────────
    def _status_cb(self, msg: VehicleStatus):
        self.status = msg

    def _setpoint_cb(self, msg: TrajectorySetpoint):
        if not self._started:
            self._started = True
            self.get_logger().info(
                f"[팔로워 {self.drone_id}] 리더 setpoint 수신 → ARM 시작")
        self._latest_setpoint = msg

    def _land_cb(self, msg: VehicleCommand):
        if msg.command == VehicleCommand.VEHICLE_CMD_NAV_LAND:
            with self._landing_lock:
                if not self._landing:
                    self._landing = True
                    self.get_logger().info(f"[팔로워 {self.drone_id}] 착륙 명령 수신 → 착륙 시작")
                    # 즉시 NAV_LAND 전송 — 타이머 다음 틱 전에 하트비트가 한 번
                    # 더 전송되는 race condition을 방지하기 위해 콜백에서 직접 전송
                    self._vehicle_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)

    # ── 타이머 ────────────────────────────────────────────────────────────────
    def _timer_cb(self):
        with self._landing_lock:
            landing = self._landing
        if landing:
            # 착지 확인 후 완전 종료 — DISARM 상태면 NAV_LAND 전송 중단
            if not self._is_armed:
                self.get_logger().info(
                    f"[팔로워 {self.drone_id}] 착륙 완료 (DISARMED) → 명령 전송 중단")
                self.done_event.set()
                return
            # 하트비트 완전 중단 — PX4가 Offboard 탈출 후 LAND 명령 수행 가능
            if self.setpoint_counter % 5 == 0:
                self._vehicle_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.setpoint_counter += 1
            return

        # 리더 setpoint 수신 전까지 IDLE — ARM/하트비트 없음
        if not self._started:
            return

        self._pub_heartbeat()

        c = self.setpoint_counter
        if c == self.CMD_ARM:
            self._arm()
        elif c > self.CMD_ARM and not self._is_armed and c % 10 == 0:
            self._arm()
        elif c == self.CMD_OFFBOARD:
            self._engage_offboard()
        elif c > self.CMD_OFFBOARD and not self._is_offboard and c % 10 == 0:
            self._engage_offboard()
        self.setpoint_counter += 1

        # 리더 setpoint 수신 시 PX4에 전달 (velocity feedforward 포함)
        if self._latest_setpoint is not None:
            sp = TrajectorySetpoint()
            sp.position  = self._latest_setpoint.position
            sp.velocity  = self._latest_setpoint.velocity
            sp.yaw       = self._latest_setpoint.yaw
            sp.timestamp = self._now_us()
            self.setpoint_pub.publish(sp)
        else:
            # 리더 setpoint 미수신 — 이륙 고도 호버링 대기
            sp = TrajectorySetpoint()
            sp.position  = [0.0, 0.0, self.takeoff_height]
            sp.yaw       = 0.0
            sp.timestamp = self._now_us()
            self.setpoint_pub.publish(sp)

    # ── ARM / Offboard ────────────────────────────────────────────────────────
    def _pub_heartbeat(self):
        msg = OffboardControlMode()
        msg.position     = True
        msg.velocity     = False
        msg.acceleration = False
        msg.attitude     = False
        msg.body_rate    = False
        msg.timestamp    = self._now_us()
        self.offboard_pub.publish(msg)

    def _arm(self):
        self._vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info(f"[팔로워 {self.drone_id}] ARM 명령 전송")

    def _engage_offboard(self):
        self._vehicle_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                          param1=1.0, param2=6.0)
        self.get_logger().info(f"[팔로워 {self.drone_id}] Offboard 모드 전환")

    def _vehicle_cmd(self, command: int, **params):
        msg = VehicleCommand()
        msg.command          = command
        msg.param1           = params.get("param1", 0.0)
        msg.param2           = params.get("param2", 0.0)
        # MAV_SYS_ID = instance + 1 이므로 drone_id + 1
        msg.target_system    = self.drone_id + 1
        msg.target_component = 1
        msg.source_system    = 1
        msg.source_component = 1
        msg.from_external    = True
        msg.timestamp        = self._now_us()
        self.command_pub.publish(msg)

    @property
    def _is_armed(self) -> bool:
        return self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    @property
    def _is_offboard(self) -> bool:
        return self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    def _now_us(self) -> int:
        return int(self.get_clock().now().nanoseconds / 1000)


# ── CLI ───────────────────────────────────────────────────────────────────────
def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--id",             type=int,   required=True,
                   help="팔로워 드론 ID (1, 2, ...)")
    p.add_argument("--takeoff-height", type=float, default=-10.0,
                   help="이륙 고도 NED 미터 (기본값: -10.0)")
    argv = [a for a in sys.argv[1:] if not a.startswith("__")]
    return p.parse_args(argv)


def main():
    args = parse_args()

    print(f"[팔로워 {args.id}] 시작 (이륙 고도 {args.takeoff_height}m)")

    rclpy.init()
    done_event = threading.Event()
    node = FollowerNode(
        drone_id       = args.id,
        takeoff_height = args.takeoff_height,
        done_event     = done_event,
    )

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print(f"[팔로워 {args.id}] 종료 중...")
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
