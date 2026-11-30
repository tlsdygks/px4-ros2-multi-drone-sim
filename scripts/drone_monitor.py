#!/usr/bin/env python3
"""
드론 상태 모니터 — GCS에서 서브프로세스로 실행됨.
VehicleLocalPosition / VehicleStatus / BatteryStatus 구독 후 JSON 라인 출력.
"""
import argparse
import json
import sys

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import BatteryStatus, VehicleLocalPosition, VehicleStatus


SPAWN_SPACING_M = 2.0  # 드론 i는 Gazebo x(=NED East) 방향으로 i×2m 오프셋 스폰


class DroneMonitorNode(Node):
    def __init__(self, total: int):
        super().__init__("drone_monitor_gcs")

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.states: dict = {}
        for i in range(total):
            did   = "drone_0" if i == 0 else f"px4_{i}"
            pre   = ""        if i == 0 else f"/px4_{i}"
            self.states[did] = {
                "idx": i, "x": 0.0, "y": 0.0, "z": 0.0,
                "armed": False, "nav_state": 0, "battery": 0.0,
            }
            self.create_subscription(
                VehicleLocalPosition,
                f"{pre}/fmu/out/vehicle_local_position_v1",
                lambda msg, d=did: self._pos_cb(msg, d), qos,
            )
            self.create_subscription(
                VehicleStatus,
                f"{pre}/fmu/out/vehicle_status_v2",
                lambda msg, d=did: self._stat_cb(msg, d), qos,
            )
            self.create_subscription(
                BatteryStatus,
                f"{pre}/fmu/out/battery_status_v1",
                lambda msg, d=did: self._bat_cb(msg, d), qos,
            )

        self.create_timer(0.5, self._publish)

    def _pos_cb(self, msg: VehicleLocalPosition, did: str):
        s = self.states[did]
        # 로컬 NED → 월드 NED 변환:
        # drone i의 스폰 위치가 Gazebo x(=NED East)로 i×SPAWN_SPACING_M 오프셋이므로
        # 월드 East(y) = 로컬 y + i×SPAWN_SPACING_M
        world_y = msg.y + s["idx"] * SPAWN_SPACING_M
        s["x"], s["y"], s["z"] = round(msg.x, 1), round(world_y, 1), round(msg.z, 1)

    def _stat_cb(self, msg: VehicleStatus, did: str):
        s = self.states[did]
        s["armed"]     = (msg.arming_state == 2)
        s["nav_state"] = msg.nav_state

    def _bat_cb(self, msg: BatteryStatus, did: str):
        self.states[did]["battery"] = round(msg.remaining * 100, 0)

    def _publish(self):
        print(json.dumps(self.states), flush=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--drones", type=int, default=2)
    args = parser.parse_args()
    rclpy.init()
    node = DroneMonitorNode(args.drones)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
