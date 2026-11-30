#!/usr/bin/env python3
"""
PX4-ROS2 멀티드론 통합 런처

사용법:
    python3 launch.py [옵션]

옵션:
    --drones N          카메라 드론(drone_0) 외 추가 드론 수 (기본값: 1)
    --no-offboard       Offboard 제어 실행 안 함
    --takeoff-height H  이륙 목표 고도 m (NED 음수, 기본값: -5.0)

예시:
    python3 launch.py                  # 드론 2대 (카메라1 + 일반1)
    python3 launch.py --drones 0       # 카메라 드론 1대만
    python3 launch.py --drones 3       # 드론 4대 (카메라1 + 일반3)
    python3 launch.py --no-offboard    # Gazebo + Docker만 실행
"""

import argparse
import math
import os
import random
import signal
import subprocess
import sys
import time
from pathlib import Path

# ── 경로 설정 ──────────────────────────────────────────────────────────────────
HOME         = Path.home()
PROJECT_DIR  = Path(__file__).parent
PX4_DIR      = HOME / "PX4-Autopilot"
MODELS_DIR   = PX4_DIR / "Tools/simulation/gazebo-classic/sitl_gazebo-classic/models"
WORLDS_DIR   = PX4_DIR / "Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds"
PLUGIN_DIR   = PX4_DIR / "build/px4_sitl_default/build_gazebo-classic"
OFFBOARD_PY      = PROJECT_DIR / "scripts/multi_drone_offboard.py"
LEADER_PY        = PROJECT_DIR / "scripts/leader_offboard.py"
FOLLOWER_PY      = PROJECT_DIR / "scripts/follower_offboard.py"
WS_PX4_ROS2_DIR  = HOME / "ws_px4_ros2"
COMPOSE_FILE = PROJECT_DIR / "docker-compose.yml"
WS_SETUP     = HOME / "ws_px4_ros2/install/setup.bash"
TMP_WORLD_DIR = PROJECT_DIR / ".tmp_worlds"

# 실행 중인 프로세스 목록 (종료 시 정리용)
_procs: list[subprocess.Popen] = []
_offboard_proc: subprocess.Popen | None = None  # 착륙 대기용 별도 추적

# ── Docker 명령 prefix 결정 (docker 그룹 멤버이면 sudo 불필요) ──────────────────
def _docker_prefix() -> list[str]:
    try:
        import grp
        docker_gid = grp.getgrnam("docker").gr_gid
        if docker_gid in os.getgroups():
            return ["docker"]
    except KeyError:
        pass
    return ["sudo", "docker"]

_DOCKER = _docker_prefix()
if _DOCKER[0] == "sudo":
    print("[Docker] 현재 사용자가 docker 그룹에 없어 sudo를 사용합니다.")
    print("[Docker] 비번 없이 사용하려면: sudo usermod -aG docker $USER  (재로그인 필요)\n")


# ── 종료 처리 ──────────────────────────────────────────────────────────────────
_cleanup_called = False

def _cleanup(signum=None, frame=None):
    global _cleanup_called
    if _cleanup_called:
        return
    _cleanup_called = True

    print("\n[런처] 종료 중...")
    # 추가 Ctrl+C 무시 (착륙 대기 중 재진입 방지)
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    signal.signal(signal.SIGTERM, signal.SIG_IGN)

    # offboard 프로세스가 살아있으면 착륙 완료까지 대기 (최대 45초)
    if _offboard_proc and _offboard_proc.poll() is None:
        print("[런처] Offboard 착륙 완료 대기 중... (최대 45초)")
        try:
            _offboard_proc.wait(timeout=45)
        except subprocess.TimeoutExpired:
            _offboard_proc.terminate()
    # 나머지 프로세스 종료 (현재 실행의 PID만 — pkill 미사용)
    for p in reversed(_procs):
        if p is _offboard_proc:
            continue
        try:
            p.kill()
        except Exception:
            pass
    # 종료 완료 대기 (최대 5초)
    deadline = time.time() + 5
    for p in _procs:
        remaining = max(0.0, deadline - time.time())
        try:
            p.wait(timeout=remaining)
        except Exception:
            pass
    subprocess.run(
        [*_DOCKER, "compose", "-f", str(COMPOSE_FILE), "down", "--timeout", "10"],
        check=False, capture_output=True
    )
    subprocess.run(
        [*_DOCKER, "network", "rm", "px4_ros2_px4_net"],
        check=False, capture_output=True
    )
    print("[런처] 종료 완료")
    sys.exit(0)


signal.signal(signal.SIGINT, _cleanup)
signal.signal(signal.SIGTERM, _cleanup)


# ── docker-compose.yml 동적 생성 ───────────────────────────────────────────────
def generate_compose(total: int) -> None:
    """total 수의 드론에 맞게 docker-compose.yml 생성."""
    lines = [
        "name: px4_ros2\n",
        "\n",
        "x-drone-defaults: &drone-defaults\n",
        "  build:\n",
        "    context: .\n",
        "    dockerfile: Dockerfile\n",
        "  volumes:\n",
        "    - /home/yohan/PX4-Autopilot:/PX4-Autopilot:rw\n",
        f"    - {HOME}/ws_px4_ros2:/ws_px4_ros2:ro\n",
        f"    - {PROJECT_DIR}:/px4_project:rw\n",
        "  networks:\n",
        "    - px4_net\n",
        "  restart: unless-stopped\n",
        "\n",
        "services:\n",
    ]

    for i in range(total):
        model = "iris_fpv_cam" if i == 0 else "iris"
        lines += [
            f"\n",
            f"  drone_{i}:\n",
            f"    <<: *drone-defaults\n",
            f"    container_name: px4_drone_{i}\n",
            f"    environment:\n",
            f"      - DRONE_ID={i}\n",
            f"      - GAZEBO_MASTER_URI=${{GAZEBO_MASTER_URI:-http://172.18.0.1:11345}}\n",
            f"      - PX4_SIM_HOSTNAME=172.18.0.1\n",
            f"      - PX4_SYS_AUTOSTART=10015\n",
            f"      - PX4_GZ_MODEL={model}\n",
            f"      - ROS_DOMAIN_ID=0\n",
            f"    ports:\n",
            f"      - \"{18570+i}:{18570+i}/udp\"\n",
            f"      - \"{14580+i}:{14580+i}/udp\"\n",
            f"      - \"{14540+i}:{14540+i}/udp\"\n",
        ]

    lines += [
        "\n",
        "networks:\n",
        "  px4_net:\n",
        "    external: true\n",
        "    name: px4_ros2_px4_net\n",
    ]

    with open(COMPOSE_FILE, "w") as f:
        f.writelines(lines)

    print(f"[런처] docker-compose.yml 생성 완료 ({total}대)")


# ── Gazebo 시작 ────────────────────────────────────────────────────────────────
def _prepare_drone_model_dirs(total: int) -> None:
    """
    드론 모델 임시 디렉토리 생성.
    - /tmp/iris_sitl_N/ : 드론 1..N-1용 포트 수정본 (lockstep=1 유지)
    gzserver 시작 전에 호출해야 하며, GAZEBO_MODEL_PATH에서 /tmp가 MODELS_DIR보다 먼저 검색되어야 함.
    """
    iris_sdf_txt = (MODELS_DIR / "iris/iris.sdf").read_text()

    # /tmp/iris_sitl_N/ — 드론 1..N-1용 포트 수정본 (lockstep=1 유지)
    for i in range(1, total):
        model_name = f"iris_sitl_{i}"
        model_dir  = Path(f"/tmp/{model_name}")
        model_dir.mkdir(exist_ok=True)

        sdf = iris_sdf_txt
        sdf = sdf.replace("<mavlink_tcp_port>4560</mavlink_tcp_port>",
                          f"<mavlink_tcp_port>{4560 + i}</mavlink_tcp_port>")
        sdf = sdf.replace("<mavlink_udp_port>14560</mavlink_udp_port>",
                          f"<mavlink_udp_port>{14560 + i}</mavlink_udp_port>")
        (model_dir / "model.sdf").write_text(sdf)
        (model_dir / "model.config").write_text(
            f'<?xml version="1.0"?>\n<model>\n'
            f'  <name>{model_name}</name>\n'
            f'  <version>1.0</version>\n'
            f'  <sdf version="1.5">model.sdf</sdf>\n'
            f'</model>\n'
        )
        print(f"[Gazebo] 드론 모델 준비: {model_name} (tcp={4560+i}, udp={14560+i}, lockstep=1)")


def _tcp_port_listening(port: int) -> bool:
    """로컬 포트가 LISTEN 상태인지 확인한다 (TCP 연결 없이 ss 명령 사용)."""
    r = subprocess.run(["ss", "-tlnH"], capture_output=True, text=True)
    for line in r.stdout.splitlines():
        # "LISTEN  0  128  0.0.0.0:4560  ..." 형태에서 포트 매칭
        parts = line.split()
        if len(parts) >= 4 and f":{port}" in parts[3]:
            return True
    return False


def _gazebo_running() -> bool:
    """gzserver 가 현재 실행 중인지 확인."""
    r = subprocess.run(["pgrep", "-f", "gzserver"], capture_output=True)
    return r.returncode == 0


def _kill_gazebo_procs() -> None:
    """_procs에 등록된 Gazebo 프로세스만 종료한다 (pkill 미사용 — 새 실행 프로세스 오살 방지)."""
    gz_procs = [p for p in _procs if p.poll() is None]
    for p in gz_procs:
        try:
            p.kill()
        except Exception:
            pass
    deadline = time.time() + 5
    for p in gz_procs:
        remaining = max(0.0, deadline - time.time())
        try:
            p.wait(timeout=remaining)
        except Exception:
            pass


def _reset_gazebo_env() -> None:
    """
    Gazebo 실행 전 잔류 프로세스·소켓·캐시를 정리한다.
    이전 실행이 비정상 종료됐을 때 gzclient 창이 안 뜨는 문제를 예방.
    """
    import socket as _socket

    print("[Gazebo] 환경 초기화 중...", end="", flush=True)

    # 1) 잔류 프로세스 종료
    any_killed = False
    for name in ("gzserver", "gzclient", "gazebo"):
        r = subprocess.run(["pgrep", "-f", name], capture_output=True)
        if r.returncode == 0:
            subprocess.run(["pkill", "-KILL", "-f", name], check=False, capture_output=True)
            any_killed = True
    if any_killed:
        time.sleep(1)

    # 2) 포트 11345 사용 여부 확인 — 여전히 점유 중이면 경고
    try:
        with _socket.create_connection(("localhost", 11345), timeout=0.5):
            print()
            print("[Gazebo] 경고: 포트 11345가 아직 사용 중입니다. 잠시 대기...")
            deadline = time.time() + 10
            while time.time() < deadline:
                time.sleep(1)
                try:
                    with _socket.create_connection(("localhost", 11345), timeout=0.5):
                        pass
                except OSError:
                    break
            else:
                print("[Gazebo] 경고: 포트 11345 해제 실패. 충돌이 발생할 수 있습니다.")
    except OSError:
        pass  # 정상 — 아무것도 사용 안 함

    # 3) Gazebo 런타임 소켓·잠금 파일 삭제
    stale_files = [
        Path("/tmp/.gazebo_master"),
        Path("/tmp/gazebo_master"),
    ]
    # /tmp 내 gazebo 관련 소켓 파일
    for p in Path("/tmp").glob("gazebo*"):
        stale_files.append(p)
    for p in stale_files:
        if p.exists():
            try:
                if p.is_dir():
                    import shutil
                    shutil.rmtree(p, ignore_errors=True)
                else:
                    p.unlink()
            except Exception:
                pass

    # 4) gzclient 로그 초기화
    gc_log = Path("/tmp/gzclient.log")
    if gc_log.exists():
        gc_log.write_text("")

    print(" 완료")


def start_gazebo(total: int, world_path: Path) -> None:
    env = os.environ.copy()
    env["GAZEBO_MASTER_URI"]  = "http://localhost:11345"
    # /tmp를 MODELS_DIR 앞에 배치: /tmp/iris/ (lockstep=0)가 원본 iris 모델보다 우선 검색됨
    env["GAZEBO_MODEL_PATH"]  = f"{MODELS_DIR}:/tmp:{env.get('GAZEBO_MODEL_PATH', '')}"
    env["GAZEBO_PLUGIN_PATH"] = f"{PLUGIN_DIR}:{env.get('GAZEBO_PLUGIN_PATH', '')}"
    env["DISPLAY"]            = env.get("DISPLAY", ":0")

    if not world_path.exists():
        print(f"[Gazebo] 경고: {world_path} 없음, empty.world 사용")
        world_path = WORLDS_DIR / "empty.world"
    print(f"[Gazebo] gzserver 시작 중... (world: {world_path.name})")
    gz_log = Path("/tmp/gzserver.log")
    gz_proc = subprocess.Popen(
        ["gzserver", str(world_path)], env=env,
        stdout=open(gz_log, "w"), stderr=open(gz_log, "a"),
    )
    _procs.append(gz_proc)

    # gzserver 준비 완료 대기 (포트 11345 오픈 확인, 최대 60초)
    import socket
    print("[Gazebo] gzserver 마스터 대기 중...", end="", flush=True)
    for _ in range(60):
        time.sleep(1)
        print(".", end="", flush=True)
        try:
            with socket.create_connection(("localhost", 11345), timeout=1):
                break
        except OSError:
            continue
    print(" 완료")

    # iris 모델의 mavlink TCP 포트(4560+) 대기 — 플러그인이 준비된 뒤에야 PX4가 정상 연결됨
    sim_ports = [4560 + i for i in range(total)]
    print(f"[Gazebo] 드론 시뮬레이터 포트 대기 중 {sim_ports}...", end="", flush=True)
    for _ in range(60):
        time.sleep(1)
        print(".", end="", flush=True)
        if all(_tcp_port_listening(p) for p in sim_ports):
            break
    print(" 완료")

    # gzclient (GUI) 시작 — 모든 포트가 열린 뒤 시작
    time.sleep(2)
    print(f"[Gazebo] GUI(gzclient) 시작 중... (DISPLAY={env.get('DISPLAY', '미설정')})")
    gc_log = Path("/tmp/gzclient.log")
    gc_proc = subprocess.Popen(
        ["gzclient"],
        env=env,
        stderr=open(gc_log, "w"),
        stdout=open(gc_log, "w"),
    )
    _procs.append(gc_proc)
    time.sleep(5)
    if gc_proc.poll() is not None:
        print(f"[Gazebo] 경고: gzclient가 즉시 종료됨 (코드={gc_proc.returncode})")
        log_txt = gc_log.read_text().strip()
        if log_txt:
            print(f"[Gazebo] gzclient 오류 로그:\n{log_txt}")
        else:
            print(f"[Gazebo] gzclient 오류 로그 없음.")
        gz_log_txt = Path("/tmp/gzserver.log").read_text().strip()[-2000:]
        if gz_log_txt:
            print(f"[Gazebo] gzserver 최근 로그:\n{gz_log_txt}")
    else:
        print(f"[Gazebo] GUI 시작됨 (PID={gc_proc.pid})")


# ── Gazebo actor(사람) 월드 파일 삽입 ──────────────────────────────────────────

# 애니메이션 종류별 설정: (skin_file, anim_file, anim_name, is_walking)
# file://media/models/ URI 사용 — 절대경로와 달리 Gazebo가 Y-up→Z-up 좌표 변환을 자동 적용해
# actor가 올바르게 직립 자세로 렌더링됨
def _m(f: str) -> str:
    return f"file://media/models/{f}"

_ANIM_STYLES = {
    "walk":    (_m("walk.dae"),    _m("walk.dae"),    "walking",   True),
    "stand":   (_m("stand.dae"),   _m("stand.dae"),   "standing",  False),
    "run":     (_m("run.dae"),     _m("run.dae"),     "running",   True),
    "talk_a":  (_m("stand.dae"),   _m("talk_a.dae"),  "talking_a", False),
    "talk_b":  (_m("stand.dae"),   _m("talk_b.dae"),  "talking_b", False),
    "sitting": (_m("sitting.dae"), _m("sitting.dae"), "sitting",   False),
}


def _actor_sdf(idx: int, x: float, y: float, style: str = "walk") -> str:
    """Gazebo <actor> SDF 블록 생성 (월드 파일에 삽입용)."""
    skin_f, anim_f, anim_name, is_walking = _ANIM_STYLES[style]
    yaw = random.uniform(0, 2 * math.pi)

    if is_walking:
        # 짧은 왕복 경로 (5 m)
        dx = math.cos(yaw) * 5.0
        dy = math.sin(yaw) * 5.0
        trajectory = (
            f'        <waypoint><time>0</time>'
            f'<pose>{x:.2f} {y:.2f} 0 0 0 {yaw:.4f}</pose></waypoint>\n'
            f'        <waypoint><time>8</time>'
            f'<pose>{x+dx:.2f} {y+dy:.2f} 0 0 0 {yaw:.4f}</pose></waypoint>\n'
            f'        <waypoint><time>16</time>'
            f'<pose>{x:.2f} {y:.2f} 0 0 0 {yaw + math.pi:.4f}</pose></waypoint>'
        )
    else:
        # 제자리 대기
        trajectory = (
            f'        <waypoint><time>0</time>'
            f'<pose>{x:.2f} {y:.2f} 0 0 0 {yaw:.4f}</pose></waypoint>\n'
            f'        <waypoint><time>1</time>'
            f'<pose>{x:.2f} {y:.2f} 0 0 0 {yaw:.4f}</pose></waypoint>'
        )

    # interpolate_x: 이동형(walk/run)만 true — 정지형은 이동방향이 없어 NaN 발생 가능
    interp_x = "true" if is_walking else "false"

    return (
        f'\n  <actor name="person_{idx}">\n'
        f'    <pose>{x:.2f} {y:.2f} 0 0 0 {yaw:.4f}</pose>\n'
        f'    <skin>\n'
        f'      <filename>{skin_f}</filename>\n'
        f'      <scale>1.0</scale>\n'
        f'    </skin>\n'
        f'    <animation name="{anim_name}">\n'
        f'      <filename>{anim_f}</filename>\n'
        f'      <scale>1.0</scale>\n'
        f'      <interpolate_x>{interp_x}</interpolate_x>\n'
        f'    </animation>\n'
        f'    <script>\n'
        f'      <loop>true</loop>\n'
        f'      <delay_start>0</delay_start>\n'
        f'      <auto_start>true</auto_start>\n'
        f'      <trajectory id="0" type="{anim_name}">\n'
        f'{trajectory}\n'
        f'      </trajectory>\n'
        f'    </script>\n'
        f'  </actor>'
    )


def build_world_file(base_world: Path, total: int, n_people: int,
                     orbit_radius: float) -> tuple[Path, list]:
    """
    base_world에 드론 <include> 와 사람 <actor> 를 삽입한 임시 world 파일 반환.

    드론은 gz model --spawn-file 대신 world 파일에 직접 포함 —
    actor 로드 후 gzserver 가 factory 메시지를 처리하지 않는 Gazebo 11 버그 우회.
    """
    inserts: list[str] = []

    # ── 드론 모델 include ──────────────────────────────────────────────────────
    print(f"[World] 드론 {total}대를 world 파일에 삽입 중...")
    for i in range(total):
        x_pos = float(i) * 2.0
        if i == 0:
            uri = "model://iris_fpv_cam"
        else:
            uri = f"model://iris_sitl_{i}"
        inserts.append(
            f'\n  <include>\n'
            f'    <uri>{uri}</uri>\n'
            f'    <name>iris_{i}</name>\n'
            f'    <pose>{x_pos:.1f} 0 0.1 0 0 0</pose>\n'
            f'  </include>'
        )
        print(f"[World]   iris_{i} @ ({x_pos:.1f}, 0, 0.1)  [{uri}]")

    # ── 사람 actor ────────────────────────────────────────────────────────────
    positions: list[tuple[float, float]] = []
    if n_people > 0:
        walk_styles   = ["walk", "walk", "run"]
        static_styles = ["stand", "talk_a", "talk_b", "sitting"]
        attempts = 0
        print(f"[World] 사람 {n_people}명을 world 파일에 삽입 중...")

        while len(positions) < n_people and attempts < n_people * 30:
            attempts += 1
            angle = random.uniform(0, 2 * math.pi)
            r     = random.uniform(orbit_radius * 0.2, orbit_radius * 0.8)
            x, y  = r * math.cos(angle), r * math.sin(angle)
            if any(math.hypot(x - px, y - py) < 3.5 for px, py in positions):
                continue
            positions.append((x, y))
            idx   = len(positions) - 1
            style = random.choice(walk_styles if random.random() < 0.7 else static_styles)
            inserts.append(_actor_sdf(idx, x, y, style))
            print(f"[World]   person_{idx}: ({x:.1f}, {y:.1f})  [{style}]")

    TMP_WORLD_DIR.mkdir(exist_ok=True)
    tmp = TMP_WORLD_DIR / f"world_{os.getpid()}.world"
    content  = base_world.read_text()
    injected = content.replace("</world>", "\n".join(inserts) + "\n\n  </world>")
    tmp.write_text(injected)
    print(f"[World] world 파일 생성 완료 → {tmp.name}")
    return tmp, positions


def _ensure_docker_network() -> None:
    """px4_ros2_px4_net 네트워크가 존재하는지 확인하고, 없으면 생성한다."""
    net_name = "px4_ros2_px4_net"
    check = subprocess.run(
        [*_DOCKER, "network", "inspect", net_name],
        capture_output=True, check=False
    )
    if check.returncode == 0:
        print(f"[Docker] 네트워크 '{net_name}' 확인 완료 (기존)")
        return
    print(f"[Docker] 네트워크 '{net_name}' 생성 중...")
    result = subprocess.run(
        [*_DOCKER, "network", "create", "--driver", "bridge",
         "--subnet", "172.18.0.0/16", net_name],
        capture_output=True, text=True, check=False
    )
    if result.returncode != 0:
        print(f"[Docker] 서브넷 지정 실패: {result.stderr.strip()}")
        print(f"[Docker] 서브넷 없이 재시도...")
        result2 = subprocess.run(
            [*_DOCKER, "network", "create", "--driver", "bridge", net_name],
            capture_output=True, text=True, check=False
        )
        if result2.returncode != 0:
            print(f"[Docker] 경고: 네트워크 생성 실패: {result2.stderr.strip()}")
        else:
            print(f"[Docker] 네트워크 '{net_name}' 생성 완료 (서브넷 자동)")
    else:
        print(f"[Docker] 네트워크 '{net_name}' 생성 완료 (172.18.0.0/16)")


def _stop_previous_containers() -> None:
    """이전 실행 컨테이너를 완전히 제거한다 (Gazebo 시작 전에 호출)."""
    print("[Docker] 이전 컨테이너 정리 중...")
    down = subprocess.run(
        [*_DOCKER, "compose", "-f", str(COMPOSE_FILE), "down", "--timeout", "10"],
        capture_output=True, text=True
    )
    if down.returncode == 0:
        for _ in range(20):
            ps = subprocess.run(
                [*_DOCKER, "compose", "-f", str(COMPOSE_FILE), "ps", "-q"],
                capture_output=True, text=True
            )
            if not ps.stdout.strip():
                break
            time.sleep(1)
    print("[Docker] 이전 컨테이너 정리 완료.")


# ── Docker 컨테이너 시작 ────────────────────────────────────────────────────────
def start_docker(total: int) -> None:
    print(f"[Docker] 컨테이너 {total}대 시작 중...")
    subprocess.run(
        [*_DOCKER, "compose", "-f", str(COMPOSE_FILE), "up", "-d", "--build"],
        check=True
    )
    print("[Docker] 컨테이너 시작 완료.")


def wait_px4_ready(total: int, timeout: int = 90) -> None:
    """각 컨테이너 내부에서 PX4 DDS 토픽 활성화를 확인 — 호스트 DDS 멀티캐스트 불필요."""
    # drone_0은 /fmu/..., drone_N≥1은 /px4_N/fmu/...
    drone_topic = {0: "/fmu/out/vehicle_status_v2"}
    for i in range(1, total):
        drone_topic[i] = f"/px4_{i}/fmu/out/vehicle_status_v2"

    ros_init = (
        "source /opt/ros/humble/setup.bash && "
        "source /ros2_ws/install/setup.bash && "
        "ROS_DOMAIN_ID=0"
    )

    print(f"[PX4] DDS 토픽 대기 중 (총 {total}대, 최대 {timeout}초)...")
    start = time.monotonic()
    deadline = start + timeout
    ready: set = set()

    while time.monotonic() < deadline:
        for drone_id in range(total):
            if drone_id in ready:
                continue
            topic = drone_topic[drone_id]
            # 컨테이너 내부에서 확인 — 로컬 루프백이므로 멀티캐스트 불필요
            check = (
                f"{ros_init} "
                f"timeout 3 ros2 topic list 2>/dev/null | grep -Fq '{topic}'"
            )
            r = subprocess.run(
                [*_DOCKER, "exec", f"px4_drone_{drone_id}", "bash", "-c", check],
                capture_output=True, timeout=8
            )
            if r.returncode == 0:
                ready.add(drone_id)
                print(f"[PX4] drone_{drone_id} 연결 확인 ({int(time.monotonic()-start)}초)")

        if len(ready) == total:
            print(f"[PX4] 모든 드론 DDS 연결 완료 ({int(time.monotonic()-start)}초 소요)")
            time.sleep(2)
            return

        missing = [i for i in range(total) if i not in ready]
        print(f"[PX4] 대기 중... 미연결 drone_{missing}")
        time.sleep(2)

    missing = [i for i in range(total) if i not in ready]
    print(f"[PX4] 경고: drone_{missing} 미연결 상태로 Offboard 시작")


# ── Offboard 제어 시작 ─────────────────────────────────────────────────────────
_ROS_SOURCE = (
    "source /opt/ros/humble/setup.bash && "
    "source /ws_px4_ros2/install/setup.bash"
)


def start_offboard(total: int, takeoff_height: float, orbit_radius: float,
                   orbit_period: float, formation: str, spacing: float,
                   form_speed: float, people_positions: list,
                   move_speed: float = 3.0,
                   return_speed: float = 3.0,
                   command_file: str = "") -> None:
    global _offboard_proc

    # Gazebo ENU (gx, gy) → PX4 NED (x=gy, y=gx) 변환
    people_str = ";".join(f"{gy:.3f},{gx:.3f}" for gx, gy in people_positions)

    # ── 팔로워 스크립트를 각 컨테이너에서 detached 실행 ────────────────────────
    for i in range(1, total):
        follower_cmd = (
            f"{_ROS_SOURCE} && "
            f"ROS_DOMAIN_ID=0 python3 -u /px4_project/scripts/follower_offboard.py "
            f"--id {i} "
            f"--takeoff-height {takeoff_height}"
        )
        proc = subprocess.Popen(
            [*_DOCKER, "exec", "-d", f"px4_drone_{i}", "bash", "-c", follower_cmd]
        )
        _procs.append(proc)
        print(f"[Offboard] 팔로워 {i} 시작 (컨테이너: px4_drone_{i})")

    # ── 리더 스크립트를 drone_0 컨테이너에서 실행 (attached — 착륙 완료 추적) ──
    leader_cmd = (
        f"{_ROS_SOURCE} && "
        f"ROS_DOMAIN_ID=0 python3 -u /px4_project/scripts/leader_offboard.py "
        f"--drones {total} "
        f"--takeoff-height {takeoff_height} "
        f"--orbit-radius {orbit_radius} "
        f"--orbit-period {orbit_period} "
        f"--formation {formation} "
        f"--spacing {spacing} "
        f"--move-speed {move_speed} "
        f"--form-speed {form_speed} "
        f"--return-speed {return_speed}"
    )
    if people_str:
        leader_cmd += f" --people='{people_str}'"
    # 호스트 경로 → 컨테이너 마운트 경로 변환 (/px4_project)
    container_cmd_file = (
        str(command_file).replace(str(PROJECT_DIR), "/px4_project", 1)
        if command_file else ""
    )
    if container_cmd_file:
        leader_cmd += f" --command-file='{container_cmd_file}'"

    print(f"[Offboard] 리더 시작 (컨테이너: px4_drone_0, 드론 {total}대, {formation} 대형)...")
    proc = subprocess.Popen(
        [*_DOCKER, "exec", "px4_drone_0", "bash", "-c", leader_cmd]
    )
    _offboard_proc = proc
    _procs.append(proc)


# ── 메인 ───────────────────────────────────────────────────────────────────────
def main():
    parser = argparse.ArgumentParser(
        description="PX4-ROS2 멀티드론 통합 런처",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=__doc__
    )
    parser.add_argument(
        "--drones", type=int, default=1, metavar="N",
        help="카메라 드론(drone_0) 외 추가 드론 수 (기본값: 1)"
    )
    parser.add_argument(
        "--no-offboard", action="store_true",
        help="Offboard 제어 실행 안 함"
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
        "--move-speed", type=float, default=3.0, metavar="V",
        help="탐색 목표 이동 속도 m/s (기본값: 3.0)"
    )
    parser.add_argument(
        "--return-speed", type=float, default=3.0, metavar="V",
        help="홈 복귀 속도 m/s (기본값: 3.0)"
    )
    parser.add_argument(
        "--num-people", type=int, default=0, metavar="N",
        help="Gazebo에 랜덤 배치할 사람 수 (기본값: 0, 사람 없음)"
    )
    parser.add_argument(
        "--world", type=str, default="forest", metavar="WORLD",
        help="Gazebo world 이름 (기본값: forest, 예: empty, yosemite, warehouse)"
    )
    parser.add_argument(
        "--command-file", type=str, default="", metavar="PATH",
        help="GCS 탐색 커맨드 파일 경로 (gcs.py가 자동 전달)"
    )
    args = parser.parse_args()

    total = args.drones + 1  # 카메라 드론(drone_0) 항상 포함

    print("=" * 50)
    print(" PX4-ROS2 멀티드론 통합 런처")
    print(f" 총 드론 수  : {total}대 (카메라 드론 1대 + 추가 {args.drones}대)")
    print(f" 이륙 고도   : {args.takeoff_height}m (NED)")
    print(f" 궤도 반지름 : {args.orbit_radius}m")
    print(f" 드론 속도   : {args.move_speed}m/s  →  순환 주기 {args.orbit_period:.1f}s")
    print(f" 대형        : {args.formation} (간격 {args.spacing}m, 대형속도 {args.form_speed}m/s)")
    print(f" 사람 수     : {args.num_people}명")
    print(f" World      : {args.world}")
    print(f" Offboard   : {'비활성' if args.no_offboard else '활성'}")
    print("=" * 50)

    # 1) docker-compose.yml 생성
    generate_compose(total)

    # 2) 드론 N≥2의 커스텀 포트 모델 디렉토리 생성 (/tmp/iris_sitl_N/)
    _prepare_drone_model_dirs(total)

    # 3) 드론 include + 사람 actor 를 삽입한 커스텀 world 파일 생성
    base_world = WORLDS_DIR / f"{args.world}.world"
    if not base_world.exists():
        print(f"[런처] 경고: {base_world} 없음, empty.world 사용")
        base_world = WORLDS_DIR / "empty.world"
    world_path, person_positions = build_world_file(base_world, total, args.num_people, args.orbit_radius)

    # 4) 이전 컨테이너 정리 + 네트워크 준비 (Gazebo 시작 전에 모든 Docker 조작 완료)
    _stop_previous_containers()
    _ensure_docker_network()

    # 5) Gazebo 환경 초기화 후 시작 (이 이후 Docker 네트워크 변경 없음)
    _reset_gazebo_env()
    start_gazebo(total, world_path)

    # 6) Docker 컨테이너 시작 (compose down 없이 up만 실행)
    start_docker(total)

    # 5-1) PX4 DDS 토픽 활성화 대기 (모든 인스턴스 준비 확인)
    wait_px4_ready(total)

    # 6) Offboard 제어 시작
    if not args.no_offboard:
        start_offboard(total, args.takeoff_height, args.orbit_radius,
                       args.orbit_period, args.formation, args.spacing,
                       args.form_speed, person_positions,
                       move_speed=args.move_speed,
                       return_speed=args.return_speed,
                       command_file=args.command_file)

    print("\n[런처] 전체 시스템 실행 완료. Ctrl+C로 종료하세요.")

    # 메인 프로세스 유지 — offboard 완료 후에도 Gazebo/Docker 유지
    offboard_done = False
    while True:
        time.sleep(1)
        if not offboard_done and _offboard_proc and _offboard_proc.poll() is not None:
            print("[런처] Offboard 제어 완료. Gazebo/Docker 유지 중 (Ctrl+C로 종료)")
            offboard_done = True


if __name__ == "__main__":
    try:
        main()
    except Exception as e:
        print(f"\n[런처] 예외 발생: {e}")
        _cleanup()
