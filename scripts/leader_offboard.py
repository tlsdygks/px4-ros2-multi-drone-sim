#!/usr/bin/env python3
"""
리더 드론 Offboard 제어 스크립트 (drone_0 컨테이너 내부 실행)

역할:
  - drone_0 직접 비행 제어 (ARM / Offboard / Setpoint)
  - 자신의 실제 위치를 기반으로 팔로워 목표 위치 계산
  - /swarm/setpoint/{i} 토픽으로 팔로워(i=1,2,...) 목표 위치 발행

사용법 (컨테이너 내부):
  python3 /px4_project/scripts/leader_offboard.py \
    --drones 3 --takeoff-height -10.0 \
    --orbit-radius 20.0 --orbit-period 60.0 \
    --formation v --spacing 3.0 \
    --command-file /px4_project/gcs_command.json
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


# 드론 스폰 간격: launch.py build_world_file()에서 x_pos = i * 2.0 (Gazebo x = NED East)
# 팔로워 i의 홈 위치는 리더(drone_0) 대비 East로 (i * SPAWN_SPACING_M) 만큼 오프셋됨
SPAWN_SPACING_M = 2.0


# ── 대형 오프셋 계산 ────────────────────────────────────────────────────────────
def compute_formation_offsets(formation: str, n: int, spacing: float):
    """각 드론의 (forward, right) 오프셋 반환."""
    offsets = []
    if formation == "v":
        for i in range(n):
            if i == 0:
                offsets.append((0.0, 0.0))
            else:
                row  = (i + 1) // 2
                side = -1 if i % 2 == 1 else 1
                offsets.append((-row * spacing, side * row * spacing))
    elif formation == "line":
        for i in range(n):
            offsets.append((-i * spacing, 0.0))
    elif formation == "diamond":
        pts = [(0.0, 0.0), (-spacing, -spacing), (-spacing, spacing), (-2.0*spacing, 0.0)]
        for i in range(n):
            offsets.append(pts[i] if i < len(pts) else (-spacing*(i//4+2), 0.0))
    elif formation == "circle":
        for i in range(n):
            a = 2.0 * math.pi * i / n
            offsets.append((spacing * math.cos(a), spacing * math.sin(a)))
    else:
        for i in range(n):
            offsets.append((-i * spacing, 0.0))
    return offsets


# ── 리더 노드 ───────────────────────────────────────────────────────────────────
class LeaderNode(Node):

    IDLE     = "idle"     # GCS 명령 대기 — ARM/Takeoff 하지 않음
    TAKEOFF  = "takeoff"
    HOVER    = "hover"
    MOVE     = "move"
    SEARCH   = "search"
    LAND     = "land"

    DETECTION_RADIUS  = 10.0
    LAND_TIMEOUT      = 25.0
    ARRIVE_THRESHOLD  = 3.0
    CMD_POLL_TICKS    = 10   # 0.1s × 10 = 1s

    def __init__(self, total_drones: int, takeoff_height: float,
                 orbit_radius: float, orbit_period: float,
                 formation: str, spacing: float,
                 people_positions: list,
                 done_event: threading.Event,
                 move_speed: float = 3.0,
                 form_speed: float = 2.0,
                 return_speed: float = 3.0,
                 command_file: str = ""):
        super().__init__("leader_offboard")

        self.get_logger().info(f"리더 초기화 (총 {total_drones}대)")

        self.total_drones    = total_drones
        self.orbit_radius    = orbit_radius
        self.orbit_period    = orbit_period
        self.takeoff_height  = takeoff_height
        self.people_positions = people_positions
        self.detected_people: set = set()
        self.done_event      = done_event
        self.flight_start    = time.monotonic()
        self.land_start      = 0.0
        self._report_done    = False

        self.move_speed      = move_speed
        self.return_speed    = return_speed
        self._current_speed  = move_speed  # 현재 이동 중 적용 속도 (move / return 전환)

        self.orbit_center    = [0.0, 0.0]
        self.command_file    = Path(command_file) if command_file else None
        self._cmd_tick       = 0
        self._search_laps    = 0
        self._land_after_home = False
        self._orbit_heading  = 0.0   # 현재 궤도 진행 방향 (팔로워 대형 정렬용)
        self._smooth_heading = 0.0   # 대형 방향에 사용하는 스무딩된 헤딩
        self._form_ramp_start = 0.0  # MOVE 시작 시각 (대형 점진 형성용)

        self.state = self.IDLE           # GCS 명령 대기 상태로 시작
        self._pending_search = None      # IDLE에서 받은 탐색 파라미터
        self.orbit_start_time = 0.0
        self.setpoint_counter = 0
        self._altitude_ready_at = 0.0   # 리더 고도 도달 시각 (팔로워 대기용)

        self.offsets = compute_formation_offsets(formation, total_drones, spacing)

        # 대형 형성 ramp 시간: 가장 먼 팔로워가 form_speed로 이동하는 데 걸리는 시간
        if len(self.offsets) > 1:
            max_offset = max(math.hypot(fwd, right) for fwd, right in self.offsets[1:])
            self._form_ramp_time = max_offset / form_speed if form_speed > 0 else 8.0
        else:
            self._form_ramp_time = 8.0

        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # ── drone_0 제어 퍼블리셔 ──────────────────────────────────────────────
        self.offboard_pub  = self.create_publisher(
            OffboardControlMode, "/fmu/in/offboard_control_mode", qos)
        self.setpoint_pub  = self.create_publisher(
            TrajectorySetpoint, "/fmu/in/trajectory_setpoint", qos)
        self.command_pub   = self.create_publisher(
            VehicleCommand, "/fmu/in/vehicle_command", qos)

        # ── drone_0 상태 구독 ─────────────────────────────────────────────────
        self.local_pos = VehicleLocalPosition()
        self.status    = VehicleStatus()
        self.create_subscription(VehicleLocalPosition,
            "/fmu/out/vehicle_local_position_v1", self._pos_cb, qos)
        self.create_subscription(VehicleStatus,
            "/fmu/out/vehicle_status_v2", self._status_cb, qos)

        # ── 팔로워 목표 위치 + 명령 퍼블리셔 ─────────────────────────────────
        self.follower_pubs     = []
        self.follower_cmd_pubs = []
        for i in range(1, total_drones):
            pub = self.create_publisher(
                TrajectorySetpoint, f"/swarm/setpoint/drone_{i}", qos)
            self.follower_pubs.append(pub)
            cpub = self.create_publisher(
                VehicleCommand, f"/px4_{i}/fmu/in/vehicle_command", qos)
            self.follower_cmd_pubs.append(cpub)
            self.get_logger().info(
                f"  팔로워 {i}: /swarm/setpoint/drone_{i}  /px4_{i}/fmu/in/vehicle_command")

        # ── 팔로워 착륙 브로드캐스트 토픽 ────────────────────────────────────
        self.swarm_land_pub = self.create_publisher(
            VehicleCommand, "/swarm/land", qos)

        self.create_timer(0.1, self._timer_cb)

        # GCS가 탐색 시작 버튼을 활성화하는 신호
        self.get_logger().info("GCS 탐색 명령 대기 중 — 탐색 시작 버튼으로 이륙 가능")

    # ── 콜백 ──────────────────────────────────────────────────────────────────
    def _pos_cb(self, msg: VehicleLocalPosition):
        self.local_pos = msg

    def _status_cb(self, msg: VehicleStatus):
        self.status = msg

    # ── 타이머 ────────────────────────────────────────────────────────────────
    def _timer_cb(self):
        if self.state == self.LAND:
            elapsed = time.monotonic() - self.land_start
            near_ground = self.local_pos.z >= -0.5
            if (near_ground or elapsed > self.LAND_TIMEOUT) and not self._report_done:
                self._report_done = True
                self._print_report()
                self.done_event.set()
            return

        if self.state == self.IDLE:
            # GCS 명령 대기 — ARM/하트비트 없음
            self._cmd_tick += 1
            if self._cmd_tick % self.CMD_POLL_TICKS == 0:
                self._check_command_file()
            return

        # ARM / Offboard 절차
        self._pub_heartbeat()
        c = self.setpoint_counter
        if c == 10:
            self._arm()
        elif c > 10 and not self._is_armed and c % 10 == 0:
            self._arm()
        elif c == 12:
            self._engage_offboard()
        elif c > 12 and not self._is_offboard and c % 10 == 0:
            self._engage_offboard()
        self.setpoint_counter += 1

        # 커맨드 파일 폴링
        self._cmd_tick += 1
        if self._cmd_tick % self.CMD_POLL_TICKS == 0:
            self._check_command_file()

        # 상태별 처리
        if self.state == self.TAKEOFF:
            self._pub_leader_setpoint(0.0, 0.0, self.takeoff_height)
            self._pub_follower_hover()   # 팔로워도 동시에 이륙 명령
            self._do_takeoff()
        elif self.state == self.HOVER:
            self._do_hover()
        elif self.state == self.MOVE:
            self._do_move()
        elif self.state == self.SEARCH:
            self._do_search()

    # ── 상태 처리 ──────────────────────────────────────────────────────────────
    def _do_takeoff(self):
        if self._is_offboard and self.local_pos.z <= self.takeoff_height + 0.3:
            now = time.monotonic()
            if self._altitude_ready_at == 0.0:
                self._altitude_ready_at = now
                self.get_logger().info(
                    "리더 고도 도달 — 팔로워 대기 중 (5초)...")
            elif now - self._altitude_ready_at >= 5.0:
                if self._pending_search:
                    # GCS에서 받은 탐색 목표로 바로 이동
                    ps = self._pending_search
                    self._pending_search = None
                    self.orbit_center  = [ps["x"], ps["y"]]
                    if ps.get("radius") is not None:
                        self.orbit_radius = ps["radius"]
                    if ps.get("period") is not None:
                        self.orbit_period = ps["period"]
                    if ps.get("altitude") is not None:
                        self.takeoff_height = ps["altitude"]
                    if ps.get("move_speed") is not None:
                        self.move_speed = ps["move_speed"]
                    self._current_speed   = self.move_speed
                    self.state            = self.MOVE
                    self._search_laps     = 0
                    self._form_ramp_start = time.monotonic()
                    self.get_logger().info(
                        f"목표 고도 도달 → 탐색 목표 이동 시작 "
                        f"N={ps['x']:.1f} E={ps['y']:.1f}")
                else:
                    self.get_logger().info("목표 고도 도달 → 호버링 대기")
                    self.state = self.HOVER
        else:
            # 고도 이탈 시 타이머 리셋
            self._altitude_ready_at = 0.0

    def _pub_follower_hover(self):
        """팔로워에게 이륙 원점 호버링 setpoint 발행 (이륙 및 호버링 중 사용)."""
        for pub in self.follower_pubs:
            sp = TrajectorySetpoint()
            sp.position  = [0.0, 0.0, self.takeoff_height]
            sp.yaw       = 0.0
            sp.timestamp = self._now_us()
            pub.publish(sp)

    def _do_hover(self):
        """각 드론 이륙 위치 호버링 대기 — 대형 없음."""
        self._pub_leader_setpoint(0.0, 0.0, self.takeoff_height)
        self._pub_follower_hover()

    def _do_move(self):
        """목표 지점으로 이동 — move_speed 속도, 헤딩 스무딩, 대형 점진 형성."""
        cx, cy = self.orbit_center
        lx, ly = self.local_pos.x, self.local_pos.y
        dx, dy = cx - lx, cy - ly
        dist = math.hypot(dx, dy)

        # ── 목표 방향 헤딩 계산 + 스무딩 (최대 1.5 rad/s) ────────────────────
        target_heading = math.atan2(dy, dx) if dist > 0.5 else self._smooth_heading
        max_turn = 1.5 * 0.1   # 1.5 rad/s × 0.1s
        diff = ((target_heading - self._smooth_heading + math.pi) % (2 * math.pi)) - math.pi
        self._smooth_heading += max(min(diff, max_turn), -max_turn)
        self._orbit_heading = self._smooth_heading

        fwd   = (math.cos(self._smooth_heading), math.sin(self._smooth_heading))
        right = (math.sin(self._smooth_heading), -math.cos(self._smooth_heading))

        # ── 이동: _current_speed 로 한 틱씩 전진 (탐색=move_speed, 복귀=return_speed) ───
        max_step = self._current_speed * 0.1
        if dist > max_step:
            tx = lx + (dx / dist) * max_step
            ty = ly + (dy / dist) * max_step
        else:
            tx, ty = cx, cy

        # velocity feedforward: 이동 방향 × 현재 속도 (도착 직전은 0으로 감속)
        speed_ff = self._current_speed if dist > self.ARRIVE_THRESHOLD else 0.0
        vx_ff = (dx / dist) * speed_ff if dist > 0.1 else 0.0
        vy_ff = (dy / dist) * speed_ff if dist > 0.1 else 0.0
        self._pub_leader_setpoint(tx, ty, self.takeoff_height, vx=vx_ff, vy=vy_ff)
        self._pub_follower_setpoints(lx, ly, fwd, right, vx=vx_ff, vy=vy_ff)

        if dist < self.ARRIVE_THRESHOLD:
            if self._land_after_home and cx == 0.0 and cy == 0.0:
                self._land_after_home = False
                self.get_logger().info("홈 도달 → 착륙 명령")
                self.state = self.LAND
                self.land_start = time.monotonic()
                self._cmd_land()
                self._cmd_followers_land()
            elif cx != 0.0 or cy != 0.0:
                self.state = self.SEARCH
                self.orbit_start_time = time.monotonic()
                self._search_laps = 0
                self.get_logger().info(f"탐색 목표 도달 (N={cx:.1f} E={cy:.1f}) → 탐색 궤도")
            else:
                self.state = self.HOVER
                self.get_logger().info("홈 도달 → 호버링")

    def _do_search(self):
        """목표 중심 반복 궤도 탐색."""
        elapsed = time.monotonic() - self.orbit_start_time
        cx, cy  = self.orbit_center
        lx, ly  = self.local_pos.x, self.local_pos.y
        self._detect_people()

        lap = int(elapsed / self.orbit_period)
        if lap > self._search_laps:
            self._search_laps = lap
            self.get_logger().info(
                f"[탐색] {lap}바퀴 완료 (N={cx:.1f} E={cy:.1f})")

        angle   = 2.0 * math.pi * (elapsed % self.orbit_period) / self.orbit_period
        ox      = cx + self.orbit_radius * math.cos(angle)
        oy      = cy + self.orbit_radius * math.sin(angle)
        heading = angle + math.pi / 2.0
        self._orbit_heading = heading
        fwd   = (math.cos(heading), math.sin(heading))
        right = (math.sin(heading), -math.cos(heading))

        # 궤도 접선 속도 feedforward: 2π×R / period = 설정 속도
        orbit_speed = 2.0 * math.pi * self.orbit_radius / self.orbit_period
        vx_ff = -math.sin(angle) * orbit_speed
        vy_ff =  math.cos(angle) * orbit_speed
        self._pub_leader_setpoint(ox, oy, self.takeoff_height, vx=vx_ff, vy=vy_ff)
        self._pub_follower_setpoints(lx, ly, fwd, right, vx=vx_ff, vy=vy_ff)

    # ── setpoint 발행 ──────────────────────────────────────────────────────────
    def _pub_leader_setpoint(self, x: float, y: float, z: float,
                              vx: float = float('nan'), vy: float = float('nan')):
        """position + velocity feedforward setpoint 발행.
        velocity feedforward 없이 position만 설정하면 PX4 위치 P게인(0.95)에 의해
        speed ≈ 0.95 × step_size (≈0.28m/s)로 제한됨. feedforward로 실제 속도 전달.
        """
        msg = TrajectorySetpoint()
        msg.position = [x, y, z]
        msg.velocity = [vx, vy, float('nan')]
        msg.yaw = self._orbit_heading
        msg.timestamp = self._now_us()
        self.setpoint_pub.publish(msg)

    def _pub_follower_setpoints(self, leader_x: float, leader_y: float,
                                 fwd: tuple, right: tuple,
                                 vx: float = float('nan'), vy: float = float('nan')):
        """리더의 현재 위치를 기준으로 각 팔로워 목표 위치 계산 후 발행.
        MOVE 시작 후 FORM_RAMP_TIME 초 동안 대형 오프셋을 0→1로 점진 증가.
        """
        # 대형 ramp: MOVE 시작 후 점진 형성 (0→1), form_speed 기반 동적 시간
        if self._form_ramp_start > 0.0:
            ramp = min(1.0, (time.monotonic() - self._form_ramp_start) / self._form_ramp_time)
        else:
            ramp = 1.0

        for i, pub in enumerate(self.follower_pubs):
            drone_id = i + 1   # follower i → drone_id = i+1
            fwd_off, right_off = self.offsets[i + 1]   # 0=leader, 1+ = followers
            # ramp 적용: 0이면 리더 위치, 1이면 완전한 대형 오프셋
            fx = leader_x + (fwd[0]*fwd_off + right[0]*right_off) * ramp
            fy = leader_y + (fwd[1]*fwd_off + right[1]*right_off) * ramp
            # 좌표계 보정: 팔로워 drone_id의 홈은 리더 대비 East(NED y)로 (drone_id * 2m) 오프셋.
            # 리더의 world NED 좌표를 팔로워의 local NED 좌표로 변환.
            fy -= drone_id * SPAWN_SPACING_M
            msg = TrajectorySetpoint()
            msg.position    = [fx, fy, self.takeoff_height]
            msg.velocity    = [vx, vy, float('nan')]
            msg.yaw         = self._orbit_heading
            msg.timestamp   = self._now_us()
            pub.publish(msg)

    # ── ARM / Offboard / Land ──────────────────────────────────────────────────
    def _pub_heartbeat(self):
        msg = OffboardControlMode()
        msg.position  = True
        msg.velocity  = False
        msg.acceleration = False
        msg.attitude  = False
        msg.body_rate = False
        msg.timestamp = self._now_us()
        self.offboard_pub.publish(msg)

    def _arm(self):
        self._vehicle_cmd(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, param1=1.0)
        self.get_logger().info("[leader] ARM 명령 전송")

    def _engage_offboard(self):
        self._vehicle_cmd(VehicleCommand.VEHICLE_CMD_DO_SET_MODE,
                          param1=1.0, param2=6.0)
        self.get_logger().info("[leader] Offboard 모드 전환")

    def _cmd_land(self):
        self._vehicle_cmd(VehicleCommand.VEHICLE_CMD_NAV_LAND)
        self.get_logger().info("[leader] LAND 명령 전송")

    def _vehicle_cmd(self, command: int, **params):
        msg = VehicleCommand()
        msg.command          = command
        msg.param1           = params.get("param1", 0.0)
        msg.param2           = params.get("param2", 0.0)
        msg.target_system    = 1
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

    # ── 커맨드 파일 폴링 ──────────────────────────────────────────────────────
    def _check_command_file(self):
        if not self.command_file or not self.command_file.exists():
            return
        try:
            data = json.loads(self.command_file.read_text())
            self.command_file.unlink(missing_ok=True)
        except Exception:
            return

        cmd = data.get("command", "")
        if cmd == "search":
            tx = float(data.get("x", 0.0))
            ty = float(data.get("y", 0.0))

            if self.state == self.IDLE:
                # 대기 중 → 탐색 파라미터 저장 후 ARM + Takeoff 시작
                self._pending_search = {
                    "x":          tx,
                    "y":          ty,
                    "radius":     float(data["radius"])     if "radius"     in data else None,
                    "period":     float(data["period"])     if "period"     in data else None,
                    "altitude":   float(data["altitude"])   if "altitude"   in data else None,
                    "move_speed": float(data["move_speed"]) if "move_speed" in data else None,
                }
                self.state = self.TAKEOFF   # ARM / Offboard 절차 시작
                self.get_logger().info(
                    f"[GCS] 탐색 명령 수신 → ARM 및 이륙 시작 "
                    f"N={tx:.1f} E={ty:.1f}")

            elif self.state in (self.HOVER, self.SEARCH, self.MOVE):
                self.orbit_center   = [tx, ty]
                self.orbit_radius   = float(data.get("radius",  self.orbit_radius))
                self.orbit_period   = float(data.get("period",  self.orbit_period))
                alt = data.get("altitude")
                if alt is not None:
                    self.takeoff_height = float(alt)
                ms = data.get("move_speed")
                if ms is not None:
                    self.move_speed = float(ms)
                self._current_speed   = self.move_speed
                self.state = self.MOVE
                self._search_laps = 0
                self._form_ramp_start = time.monotonic()
                self.get_logger().info(
                    f"[GCS] 탐색 명령 → N={tx:.1f} E={ty:.1f} "
                    f"반경={self.orbit_radius:.0f}m 주기={self.orbit_period:.0f}s "
                    f"이동속도={self.move_speed:.1f}m/s")

        elif cmd in ("home", "home_land") and self.state in (self.TAKEOFF, self.HOVER, self.MOVE, self.SEARCH):
            self.orbit_center      = [0.0, 0.0]
            self._land_after_home  = (cmd == "home_land")
            rs = data.get("return_speed")
            if rs is not None:
                self.return_speed = float(rs)
            self._current_speed    = self.return_speed  # 복귀 속도
            self.state = self.MOVE
            self._search_laps = 0
            self._form_ramp_start = time.monotonic()
            self.get_logger().info(
                f"[GCS] 홈 복귀 명령 (도달 후 {'착륙' if self._land_after_home else '호버링'}) "
                f"복귀속도={self.return_speed:.1f}m/s")

    # ── 사람 감지 ──────────────────────────────────────────────────────────────
    def _detect_people(self):
        if not self.people_positions:
            return
        x0, y0 = self.local_pos.x, self.local_pos.y
        for i, (px, py) in enumerate(self.people_positions):
            if i not in self.detected_people:
                if math.hypot(x0 - px, y0 - py) < self.DETECTION_RADIUS:
                    self.detected_people.add(i)
                    self.get_logger().info(
                        f"[감지] person_{i} 발견! 위치({px:.1f},{py:.1f}) "
                        f"누적 {len(self.detected_people)}/{len(self.people_positions)}명")

    # ── 착륙 ──────────────────────────────────────────────────────────────────
    def _cmd_followers_land(self):
        """팔로워 스크립트에 착륙 브로드캐스트 + 각 PX4에 NAV_LAND 직접 전송."""
        # ① /swarm/land 브로드캐스트 — 팔로워 스크립트가 하트비트를 중단하도록
        bcast = VehicleCommand()
        bcast.command          = VehicleCommand.VEHICLE_CMD_NAV_LAND
        bcast.target_system    = 0   # broadcast
        bcast.target_component = 0
        bcast.source_system    = 1
        bcast.source_component = 1
        bcast.from_external    = True
        bcast.timestamp        = self._now_us()
        self.swarm_land_pub.publish(bcast)

        # ② 각 팔로워 PX4 네임스페이스로 NAV_LAND 직접 전송
        for i, cpub in enumerate(self.follower_cmd_pubs):
            msg = VehicleCommand()
            msg.command          = VehicleCommand.VEHICLE_CMD_NAV_LAND
            msg.param1           = 0.0
            msg.param2           = 0.0
            msg.target_system    = (i + 1) + 1   # follower index i → drone id i+1 → sys_id i+2
            msg.target_component = 1
            msg.source_system    = 1
            msg.source_component = 1
            msg.from_external    = True
            msg.timestamp        = self._now_us()
            cpub.publish(msg)
        if self.follower_cmd_pubs:
            self.get_logger().info(
                f"[leader] 팔로워 {len(self.follower_cmd_pubs)}대 착륙 명령 전송")

    def land_all(self):
        self._cmd_land()
        self._cmd_followers_land()

    def _print_report(self):
        total_t = time.monotonic() - self.flight_start
        n_t = len(self.people_positions)
        n_f = len(self.detected_people)
        print("\n" + "=" * 50)
        print(" 비행 결과 보고")
        print(f" 총 비행 시간   : {total_t:.0f}초")
        if n_t > 0:
            print(f" 감지된 사람 수 : {n_f}/{n_t}명")
        else:
            print(" 감지 대상 없음")
        print("=" * 50 + "\n")


# ── CLI ──────────────────────────────────────────────────────────────────────
def parse_args():
    p = argparse.ArgumentParser()
    p.add_argument("--drones",        type=int,   default=2)
    p.add_argument("--takeoff-height",type=float, default=-10.0)
    p.add_argument("--orbit-radius",  type=float, default=20.0)
    p.add_argument("--orbit-period",  type=float, default=60.0)
    p.add_argument("--formation",     type=str,   default="v")
    p.add_argument("--spacing",       type=float, default=3.0)
    p.add_argument("--move-speed",    type=float, default=3.0,
                   help="탐색 위치 이동 속도 m/s (기본값: 3.0)")
    p.add_argument("--form-speed",   type=float, default=2.0,
                   help="대형 형성 속도 m/s (기본값: 2.0)")
    p.add_argument("--return-speed", type=float, default=3.0,
                   help="홈 복귀 속도 m/s (기본값: 3.0)")
    p.add_argument("--people",        type=str,   default="")
    p.add_argument("--command-file",  type=str,   default="")
    argv = [a for a in sys.argv[1:] if not a.startswith("__")]
    return p.parse_args(argv)


def main():
    args = parse_args()

    people_positions = []
    if args.people:
        for entry in args.people.split(";"):
            entry = entry.strip()
            if entry:
                x, y = map(float, entry.split(","))
                people_positions.append((x, y))

    print(f"[리더] 드론 {args.drones}대 / 고도 {args.takeoff_height}m / "
          f"반경 {args.orbit_radius}m / 대형 {args.formation}")

    rclpy.init()
    done_event = threading.Event()
    node = LeaderNode(
        total_drones   = args.drones,
        takeoff_height = args.takeoff_height,
        orbit_radius   = args.orbit_radius,
        orbit_period   = args.orbit_period,
        formation      = args.formation,
        spacing        = args.spacing,
        people_positions = people_positions,
        done_event     = done_event,
        move_speed     = args.move_speed,
        form_speed     = args.form_speed,
        return_speed   = args.return_speed,
        command_file   = args.command_file,
    )

    try:
        while not done_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        if node.state != node.LAND:
            node.land_all()
            node.land_start = time.monotonic()
            node.state = node.LAND
        print("[리더] 착륙 대기 중...")
        deadline = time.monotonic() + node.LAND_TIMEOUT
        while time.monotonic() < deadline and not done_event.is_set():
            try:
                rclpy.spin_once(node, timeout_sec=0.1)
            except Exception:
                break
        if not node._report_done:
            node._print_report()
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
