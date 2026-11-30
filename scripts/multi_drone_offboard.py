#!/usr/bin/env python3
"""
PX4-ROS2 멀티드론 Offboard 제어 스크립트

사용법:
    python3 multi_drone_offboard.py [옵션]

옵션:
    --drones N              제어할 총 드론 수 (기본값: 2)
    --takeoff-height H      이륙 목표 고도 NED 미터 (기본값: -5.0)
    --orbit-radius R        원형 궤도 반지름 미터 (기본값: 20.0)
    --orbit-period T        한 바퀴 순환 시간 초 (기본값: 60.0)
    --formation TYPE        대형 종류 v|line|diamond|circle (기본값: v)
    --spacing S             대형 내 드론 간격 미터 (기본값: 3.0)
    --form-speed V          대형 완성 시 최대 이동 속도 m/s (기본값: 2.0)
    --people STR            사람 위치 목록 "x,y;x,y;..." (PX4 NED 좌표)

토픽 네임스페이스:
    drone_0 (instance 0): /fmu/in/...      /fmu/out/...
    drone_i (instance i): /px4_i/fmu/in/... /px4_i/fmu/out/...
"""

import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (
    OffboardControlMode,
    TrajectorySetpoint,
    VehicleCommand,
    VehicleLocalPosition,
    VehicleStatus,
)


def compute_formation_offsets(formation: str, n: int, spacing: float):
    """각 드론의 (forward, right) 오프셋 반환 (대형 기준, 미터)."""
    offsets = []
    if formation == "v":
        for i in range(n):
            if i == 0:
                offsets.append((0.0, 0.0))
            else:
                row = (i + 1) // 2
                side = -1 if i % 2 == 1 else 1
                offsets.append((-row * spacing, side * row * spacing))
    elif formation == "line":
        for i in range(n):
            offsets.append((-i * spacing, 0.0))
    elif formation == "diamond":
        diamond = [(0.0, 0.0), (-spacing, -spacing), (-spacing, spacing), (-2.0 * spacing, 0.0)]
        for i in range(n):
            if i < len(diamond):
                offsets.append(diamond[i])
            else:
                offsets.append((-spacing * (i // 4 + 2), 0.0))
    elif formation == "circle":
        for i in range(n):
            angle = 2.0 * math.pi * i / n
            offsets.append((spacing * math.cos(angle), spacing * math.sin(angle)))
    else:
        for i in range(n):
            offsets.append((-i * spacing, 0.0))
    return offsets


class DroneController:
    """단일 드론의 Offboard 제어를 담당하는 클래스."""

    def __init__(self, node: Node, namespace: str, system_id: int, takeoff_height: float = -5.0):
        self.node = node
        self.ns = namespace
        self.system_id = system_id
        self.takeoff_height = takeoff_height
        self.setpoint_counter = 0
        self.local_position = VehicleLocalPosition()
        self.vehicle_status = VehicleStatus()

        prefix = f"/{namespace}" if namespace else ""

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.offboard_mode_pub = node.create_publisher(
            OffboardControlMode, f"{prefix}/fmu/in/offboard_control_mode", qos
        )
        self.trajectory_pub = node.create_publisher(
            TrajectorySetpoint, f"{prefix}/fmu/in/trajectory_setpoint", qos
        )
        self.vehicle_command_pub = node.create_publisher(
            VehicleCommand, f"{prefix}/fmu/in/vehicle_command", qos
        )

        node.create_subscription(
            VehicleLocalPosition,
            f"{prefix}/fmu/out/vehicle_local_position_v1",
            self._local_position_cb,
            qos,
        )
        node.create_subscription(
            VehicleStatus,
            f"{prefix}/fmu/out/vehicle_status_v2",
            self._vehicle_status_cb,
            qos,
        )

        node.get_logger().info(
            f"[{self.label}] 초기화 완료 (prefix='{prefix}', system_id={system_id})"
        )

    @property
    def label(self) -> str:
        return self.ns if self.ns else "drone_0"

    def _local_position_cb(self, msg: VehicleLocalPosition):
        self.local_position = msg

    def _vehicle_status_cb(self, msg: VehicleStatus):
        self.vehicle_status = msg

    # ── 명령 발행 ──────────────────────────────────────────────────────────────

    def publish_offboard_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.velocity = False
        msg.acceleration = False
        msg.attitude = False
        msg.body_rate = False
        msg.timestamp = self._now_us()
        self.offboard_mode_pub.publish(msg)

    def publish_position_setpoint(self, x: float, y: float, z: float):
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.yaw = 0.0
        msg.timestamp = self._now_us()
        self.trajectory_pub.publish(msg)

    def arm(self):
        self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.node.get_logger().info(f"[{self.label}] ARM 명령 전송")

    def disarm(self):
        self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=0.0)
        self.node.get_logger().info(f"[{self.label}] DISARM 명령 전송")

    def engage_offboard_mode(self):
        self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, param1=1.0, param2=6.0)
        self.node.get_logger().info(f"[{self.label}] Offboard 모드 전환 명령 전송")

    def land(self):
        try:
            self._send_vehicle_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
            self.node.get_logger().info(f"[{self.label}] LAND 명령 전송")
        except Exception:
            pass

    def _send_vehicle_command(self, command: int, **params):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = params.get("param1", 0.0)
        msg.param2 = params.get("param2", 0.0)
        msg.param3 = params.get("param3", 0.0)
        msg.param4 = params.get("param4", 0.0)
        msg.param5 = params.get("param5", 0.0)
        msg.param6 = params.get("param6", 0.0)
        msg.param7 = params.get("param7", 0.0)
        msg.target_system = self.system_id
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self._now_us()
        self.vehicle_command_pub.publish(msg)

    def _now_us(self) -> int:
        return int(self.node.get_clock().now().nanoseconds / 1000)

    @property
    def is_offboard(self) -> bool:
        return self.vehicle_status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD

    @property
    def is_armed(self) -> bool:
        return self.vehicle_status.arming_state == VehicleStatus.ARMING_STATE_ARMED

    @property
    def reached_takeoff_height(self) -> bool:
        return self.local_position.z <= self.takeoff_height


class MultiDroneNode(Node):
    """N대의 드론을 동시에 제어하는 ROS2 노드."""

    TAKEOFF  = "takeoff"
    HOVER    = "hover"   # 이륙 완료 후 원점 호버링 대기
    MOVE     = "move"    # 탐색 목표 위치로 이동 중
    SEARCH   = "search"  # 목표 중심 궤도 탐색 중
    LAND     = "land"

    DETECTION_RADIUS = 10.0  # 사람 감지 반경 (미터, 수평 거리)
    LAND_TIMEOUT     = 25.0  # 착륙 완료 대기 최대 시간 (초)
    ARRIVE_THRESHOLD = 3.0   # 목표 도달 판정 반경 (미터)
    CMD_POLL_TICKS   = 10    # 커맨드 파일 폴링 주기 (0.1s × 10 = 1s)

    def __init__(self, total_drones: int, takeoff_height: float,
                 orbit_radius: float, orbit_period: float,
                 formation: str, spacing: float,
                 people_positions: list,
                 done_event: threading.Event,
                 command_file: str = ""):
        super().__init__("multi_drone_offboard")

        self.get_logger().info(f"총 {total_drones}대 드론 초기화 중...")

        self.orbit_radius    = orbit_radius
        self.orbit_period    = orbit_period
        self.takeoff_height  = takeoff_height
        self.people_positions = people_positions  # list of (x, y) PX4 NED
        self.detected_people: set = set()
        self.done_event      = done_event
        self.flight_start_time = time.monotonic()
        self.land_start_time: float = 0.0
        self._report_printed = False

        # 탐색 상태
        self.orbit_center      = [0.0, 0.0]  # [x, y] NED — 홈=원점, 탐색 시 목표 좌표
        self.command_file      = Path(command_file) if command_file else None
        self._cmd_tick         = 0
        self._search_laps      = 0           # 탐색 완료 바퀴 수 (로그용)
        self._land_after_home  = False       # 홈 도달 후 자동 착륙 여부

        self.drones = [
            DroneController(
                node=self,
                namespace="" if i == 0 else f"px4_{i}",
                system_id=i + 1,
                takeoff_height=takeoff_height,
            )
            for i in range(total_drones)
        ]

        self.offsets = compute_formation_offsets(formation, total_drones, spacing)
        self.state = self.TAKEOFF
        self.orbit_start_time: float = 0.0
        self._status_tick = 0

        self.create_timer(0.1, self._timer_cb)

    def _timer_cb(self):
        if self.state == self.LAND:
            elapsed = time.monotonic() - self.land_start_time
            all_near_ground = all(d.local_position.z >= -0.5 for d in self.drones)
            if (all_near_ground or elapsed > self.LAND_TIMEOUT) and not self._report_printed:
                self._report_printed = True
                self._print_report()
                self.done_event.set()
            return

        for drone in self.drones:
            drone.publish_offboard_heartbeat()

            c = drone.setpoint_counter
            if c == 10:
                drone.arm()
            elif c > 10 and not drone.is_armed and c % 10 == 0:
                drone.arm()
            elif c == 12:
                drone.engage_offboard_mode()
            elif c > 12 and not drone.is_offboard and c % 10 == 0:
                drone.engage_offboard_mode()

            drone.setpoint_counter += 1

        # 2초마다 ARM/Offboard 상태 로그
        self._status_tick += 1
        if self._status_tick % 20 == 0:
            for drone in self.drones:
                armed = "ARM" if drone.is_armed else "미ARM"
                mode  = "OFFBOARD" if drone.is_offboard else "대기"
                alt   = drone.local_position.z
                self.get_logger().info(
                    f"[{drone.label}] {armed} | {mode} | z={alt:.1f}m"
                )

            if self.state == self.TAKEOFF:
                drone.publish_position_setpoint(0.0, 0.0, self.takeoff_height)

        # 커맨드 파일 폴링 (1초마다)
        self._cmd_tick += 1
        if self._cmd_tick % self.CMD_POLL_TICKS == 0:
            self._check_command_file()

        if self.state == self.TAKEOFF:
            self._do_takeoff()
        elif self.state == self.HOVER:
            self._do_hover()
        elif self.state == self.MOVE:
            self._do_move()
        elif self.state == self.SEARCH:
            self._do_search()

    def _do_takeoff(self):
        if all(d.is_offboard and d.reached_takeoff_height for d in self.drones):
            self.get_logger().info("모든 드론 목표 고도 도달 → 호버링 대기")
            self.state = self.HOVER

    def _check_command_file(self):
        """GCS 커맨드 파일을 읽어 탐색/복귀 명령을 처리한다."""
        if not self.command_file or not self.command_file.exists():
            return
        try:
            data = json.loads(self.command_file.read_text())
            self.command_file.unlink(missing_ok=True)
        except Exception:
            return

        cmd = data.get("command", "")
        if cmd == "search" and self.state in (self.HOVER, self.SEARCH, self.MOVE):
            tx = float(data.get("x", 0.0))
            ty = float(data.get("y", 0.0))
            self.orbit_center  = [tx, ty]
            self.orbit_radius  = float(data.get("radius",   self.orbit_radius))
            self.orbit_period  = float(data.get("period",   self.orbit_period))
            alt = data.get("altitude")
            if alt is not None:
                self.takeoff_height = float(alt)
                for d in self.drones:
                    d.takeoff_height = float(alt)
            self.state = self.MOVE
            self._search_laps = 0
            self.get_logger().info(
                f"[GCS] 탐색 명령 수신 → 목표 N={tx:.1f} E={ty:.1f}  "
                f"반경={self.orbit_radius:.0f}m  주기={self.orbit_period:.0f}s"
            )
        elif cmd in ("home", "home_land") and self.state in (self.HOVER, self.MOVE, self.SEARCH):
            self.orbit_center = [0.0, 0.0]
            self._land_after_home = (cmd == "home_land")
            self.state = self.MOVE
            self._search_laps = 0
            self.get_logger().info(
                f"[GCS] 홈 복귀 명령 수신 (도달 후 {'착륙' if self._land_after_home else '호버링'})"
            )

    def _orbit_setpoints(self, center_x: float, center_y: float, elapsed: float):
        """주어진 중심점 기준으로 대형 궤도 setpoint를 발행한다."""
        angle   = 2.0 * math.pi * (elapsed % self.orbit_period) / self.orbit_period
        ox      = center_x + self.orbit_radius * math.cos(angle)
        oy      = center_y + self.orbit_radius * math.sin(angle)
        heading = angle + math.pi / 2.0
        fwd     = (math.cos(heading), math.sin(heading))
        right   = (math.sin(heading), -math.cos(heading))
        for i, drone in enumerate(self.drones):
            fwd_off, right_off = self.offsets[i]
            x = ox + fwd[0] * fwd_off + right[0] * right_off
            y = oy + fwd[1] * fwd_off + right[1] * right_off
            drone.publish_position_setpoint(x, y, self.takeoff_height)

    def _detect_people(self):
        """drone_0 기준으로 사람 감지를 처리한다."""
        if not self.people_positions:
            return
        d0 = self.drones[0]
        x0, y0 = d0.local_position.x, d0.local_position.y
        for i, (px, py) in enumerate(self.people_positions):
            if i not in self.detected_people:
                if math.hypot(x0 - px, y0 - py) < self.DETECTION_RADIUS:
                    self.detected_people.add(i)
                    total = len(self.people_positions)
                    found = len(self.detected_people)
                    self.get_logger().info(
                        f"[감지] person_{i} 발견! "
                        f"위치({px:.1f}, {py:.1f})  누적 {found}/{total}명"
                    )

    def _do_hover(self):
        """이륙 완료 후 원점(대형 중심)에서 호버링 대기."""
        fwd   = (1.0, 0.0)
        right = (0.0, 1.0)
        for i, drone in enumerate(self.drones):
            fwd_off, right_off = self.offsets[i]
            x = fwd[0] * fwd_off + right[0] * right_off
            y = fwd[1] * fwd_off + right[1] * right_off
            drone.publish_position_setpoint(x, y, self.takeoff_height)

    def _do_move(self):
        """군집을 탐색 목표 위치로 이동시킨다. 도달하면 SEARCH로 전환."""
        cx, cy = self.orbit_center
        d0 = self.drones[0]
        dist = math.hypot(d0.local_position.x - cx, d0.local_position.y - cy)

        # 대형 유지하며 목표 방향으로 이동
        dx, dy = cx - d0.local_position.x, cy - d0.local_position.y
        heading = math.atan2(dy, dx) if dist > 0.1 else 0.0
        fwd   = (math.cos(heading), math.sin(heading))
        right = (math.sin(heading), -math.cos(heading))
        for i, drone in enumerate(self.drones):
            fwd_off, right_off = self.offsets[i]
            x = cx + fwd[0] * fwd_off + right[0] * right_off
            y = cy + fwd[1] * fwd_off + right[1] * right_off
            drone.publish_position_setpoint(x, y, self.takeoff_height)

        if dist < self.ARRIVE_THRESHOLD:
            is_home = (cx == 0.0 and cy == 0.0)
            if is_home:
                if self._land_after_home:
                    self._land_after_home = False
                    self.get_logger().info("[GCS] 홈 위치 도달 → 착륙 명령 전송")
                    self.state = self.LAND
                    self.land_start_time = time.monotonic()
                    self.land_all()
                else:
                    self.state = self.HOVER
                    self.get_logger().info("[GCS] 홈 위치 도달 → 호버링 대기")
            else:
                self.state = self.SEARCH
                self.orbit_start_time = time.monotonic()
                self._search_laps = 0
                self.get_logger().info(
                    f"[탐색] 목표 도달 (N={cx:.1f} E={cy:.1f}) → 탐색 궤도 시작"
                )

    def _do_search(self):
        """목표 중심으로 반복 궤도 탐색. 커맨드 파일로만 종료."""
        elapsed = time.monotonic() - self.orbit_start_time
        cx, cy  = self.orbit_center
        self._detect_people()

        # 한 바퀴 완료 시 로그 (계속 탐색)
        lap = int(elapsed / self.orbit_period)
        if lap > self._search_laps:
            self._search_laps = lap
            self.get_logger().info(
                f"[탐색] {lap}바퀴 완료 — 목표 N={cx:.1f} E={cy:.1f}  계속 탐색 중..."
            )

        self._orbit_setpoints(cx, cy, elapsed)

    def land_all(self):
        self.get_logger().info("모든 드론 착륙 명령 전송...")
        for drone in self.drones:
            drone.land()

    def _print_report(self):
        total_time = time.monotonic() - self.flight_start_time
        n_total = len(self.people_positions)
        n_found = len(self.detected_people)

        print("\n" + "=" * 50)
        print(" 비행 결과 보고")
        print(f" 총 비행 시간   : {total_time:.0f}초")
        if n_total > 0:
            print(f" 감지된 사람 수 : {n_found}/{n_total}명")
            for i in range(n_total):
                x, y = self.people_positions[i]
                tag = "[감지]" if i in self.detected_people else "[미감지]"
                print(f"   {tag} person_{i}: ({x:.1f}, {y:.1f})")
        else:
            print(" 감지 대상 없음")
        print("=" * 50 + "\n")


def parse_args():
    parser = argparse.ArgumentParser(description="PX4-ROS2 멀티드론 Offboard 제어")
    parser.add_argument(
        "--drones", type=int, default=2, metavar="N",
        help="제어할 총 드론 수 (기본값: 2)"
    )
    parser.add_argument(
        "--takeoff-height", type=float, default=-5.0, metavar="H",
        help="이륙 목표 고도 NED 미터 (기본값: -5.0)"
    )
    parser.add_argument(
        "--orbit-radius", type=float, default=20.0, metavar="R",
        help="원형 궤도 반지름 미터 (기본값: 20.0)"
    )
    parser.add_argument(
        "--orbit-period", type=float, default=60.0, metavar="T",
        help="한 바퀴 순환 시간 초 (기본값: 60.0)"
    )
    parser.add_argument(
        "--formation", type=str, default="v",
        choices=["v", "line", "diamond", "circle"],
        help="대형 종류 (기본값: v)"
    )
    parser.add_argument(
        "--spacing", type=float, default=3.0, metavar="S",
        help="대형 내 드론 간격 미터 (기본값: 3.0)"
    )
    parser.add_argument(
        "--form-speed", type=float, default=2.0, metavar="V",
        help="대형 완성 시 최대 이동 속도 m/s (기본값: 2.0)"
    )
    parser.add_argument(
        "--people", type=str, default="", metavar="STR",
        help="사람 위치 목록 'x,y;x,y;...' (PX4 NED 좌표, launch.py가 자동 전달)"
    )
    parser.add_argument(
        "--command-file", type=str, default="", metavar="PATH",
        help="GCS 탐색 커맨드 파일 경로 (launch.py가 자동 전달)"
    )
    argv = [a for a in sys.argv[1:] if not a.startswith("__")]
    return parser.parse_args(argv)


def main():
    args = parse_args()

    # 사람 위치 파싱
    people_positions: list = []
    if args.people:
        for entry in args.people.split(";"):
            entry = entry.strip()
            if entry:
                x, y = map(float, entry.split(","))
                people_positions.append((x, y))

    print(
        f"멀티 드론 Offboard 제어 시작... "
        f"(드론 {args.drones}대, 고도 {args.takeoff_height}m, "
        f"반지름 {args.orbit_radius}m, 주기 {args.orbit_period}s, "
        f"대형 {args.formation}, 감지 대상 {len(people_positions)}명)"
    )

    rclpy.init()
    done_event = threading.Event()
    node = MultiDroneNode(
        total_drones=args.drones,
        takeoff_height=args.takeoff_height,
        orbit_radius=args.orbit_radius,
        orbit_period=args.orbit_period,
        formation=args.formation,
        spacing=args.spacing,
        people_positions=people_positions,
        done_event=done_event,
        command_file=args.command_file,
    )

    try:
        # done_event가 set되면 (착륙 완료) 루프 종료
        while not done_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        # 수동 종료: 착륙 후 보고
        if node.state != node.LAND:
            node.land_all()
            node.land_start_time = time.monotonic()
            node.state = node.LAND
        print("[Offboard] 착륙 완료 대기 중...")
        deadline = time.monotonic() + node.LAND_TIMEOUT
        while time.monotonic() < deadline and not done_event.is_set():
            try:
                rclpy.spin_once(node, timeout_sec=0.1)
            except Exception:
                break
        if not node._report_printed:
            node._print_report()
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
