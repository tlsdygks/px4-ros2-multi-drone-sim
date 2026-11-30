# PX4-ROS2 멀티드론 자율 탐색 시스템

Docker + PX4 SITL + ROS2 Humble 기반 멀티드론 편대 비행 및 자율 탐색 시뮬레이션 플랫폼.
최대 10대의 드론이 리더-팔로워 구조로 편대 비행하며, GCS GUI에서 실시간으로 제어합니다.

---

## 주요 기능

- 최대 10대 드론 동시 제어 (리더 1대 + 팔로워 최대 9대)
- V자 / 라인 / 다이아몬드 / 원형 4가지 편대 대형
- GCS에서 탐색 목표 지정 → 편대 이동 → 원형 궤도 탐색
- 가상 사람(Gazebo Actor) 자동 감지 및 보고
- 탐색 속도 · 복귀 속도 · 대형 형성 속도 독립 설정
- 실시간 2D 지도 (줌 · 패닝 지원)
- Velocity feedforward로 설정 속도 정밀 추종

---

## 시스템 구성

| 구성 요소 | 역할 |
|-----------|------|
| `gcs.py` | PyQt5 GCS GUI — 시스템 제어 진입점 |
| `launch.py` | 전체 시스템 런처 (Gazebo → Docker → Offboard 순서 기동) |
| `scripts/leader_offboard.py` | 리더 드론 비행 제어 + 팔로워 setpoint 계산 |
| `scripts/follower_offboard.py` | 팔로워 드론 제어 (리더 setpoint 수신 → PX4 전달) |
| `scripts/drone_monitor.py` | 드론 상태 ROS2 수신 → JSON 파일로 GCS에 전달 |
| `entrypoint.sh` | 컨테이너 시작 스크립트 (DDS Agent + PX4 SITL 기동) |

---

## 요구사항

- Ubuntu 22.04
- ROS2 Humble
- Gazebo Classic 11
- Docker + Docker Compose v2
- PX4-Autopilot (호스트 빌드): `~/PX4-Autopilot`
- px4_msgs 빌드된 ROS2 워크스페이스: `~/ws_px4_ros2`
- Python 패키지: `pip3 install PyQt5`

---

## 빠른 시작

### 방법 1 — GCS GUI 사용 (권장)

```bash
python3 gcs.py
```

GCS 창이 열리면 아래 GCS 사용법을 참고하세요.

### 방법 2 — CLI 직접 실행

```bash
# 드론 2대, 숲 환경 (기본)
python3 launch.py

# 옵션 예시
python3 launch.py --drones 3 --takeoff-height -10.0 --world yosemite
python3 launch.py --drones 1 --move-speed 5.0 --return-speed 5.0
```

`Ctrl+C`로 전체 종료 (드론 자동 착륙 후 종료).

---

## GCS 사용법

### 1. GCS 실행

```bash
python3 gcs.py
```

### 2. 시스템 설정

GCS 왼쪽 패널의 **시스템 설정** 항목을 원하는 값으로 설정합니다.

| 파라미터 | 범위 | 기본값 | 설명 |
|----------|------|--------|------|
| 드론 수 | 1 ~ 10 | 2 | 제어할 총 드론 수 (리더 1대 + 팔로워 최대 9대) |
| 이륙 고도 | 3 ~ 100 m | 10 m | 이륙 후 호버링 고도 |
| 탐색 반경 | 5 ~ 200 m | 20 m | 원형 궤도 탐색 반지름 |
| 탐색 이동 속도 | 0.5 ~ 20 m/s | 3.0 m/s | 탐색 목표로 이동하는 속도 및 궤도 비행 속도 |
| 대형 형성 속도 | 0.5 ~ 10 m/s | 2.0 m/s | 팔로워가 대형을 갖추는 속도 |
| 홈 복귀 속도 | 0.5 ~ 20 m/s | 3.0 m/s | 임무 종료 후 홈으로 복귀하는 속도 |
| 대형 종류 | v / line / diamond / circle | v | 편대 대형 형태 |
| 드론 간격 | 1 ~ 20 m | 3.0 m | 대형 내 드론 간격 |
| 사람 수 | 0 ~ 20 | 0 | Gazebo에 랜덤 배치할 가상 인물 수 |
| World | forest / empty / yosemite / warehouse | forest | Gazebo 시뮬레이션 환경 |

### 3. 시스템 시작

**시스템 시작** 버튼을 누릅니다.

내부적으로 아래 순서로 자동 기동됩니다:

1. `docker-compose.yml` 동적 생성
2. Gazebo Classic 시작 (gzserver + gzclient)
3. Docker 컨테이너 기동 (각 드론별 PX4 SITL + DDS Agent)
4. PX4 DDS 토픽 활성화 대기
5. 리더·팔로워 Offboard 스크립트 실행
6. 드론 자동 이륙

로그 창에서 진행 상황을 확인할 수 있습니다.

### 4. 탐색 임무

드론이 이륙 완료되어 **호버링 중** 배너가 표시되면 **탐색 시작** 버튼이 활성화됩니다.

1. **목표 North / East** 좌표 입력 (NED 미터 단위, 원점 = 드론 이륙 위치)
2. **탐색 시작** 버튼 클릭
   - 드론 편대가 목표 위치로 이동 (`탐색 이동 속도` 적용)
   - 목표 도달 후 원형 궤도 탐색 시작 (`탐색 반경` 기준)
   - 탐색 중 가상 사람 감지 시 로그에 표시
3. **홈 복귀 및 착륙** 버튼 클릭
   - 편대가 홈으로 복귀 (`홈 복귀 속도` 적용)
   - 홈 도달 후 자동 착륙

### 5. 2D 지도

오른쪽 상단의 2D 지도에서 드론 위치를 실시간으로 확인할 수 있습니다.

| 조작 | 동작 |
|------|------|
| 마우스 휠 | 줌 인/아웃 (커서 위치 고정) |
| 마우스 드래그 | 지도 이동 (패닝) |
| 더블클릭 | 기본 보기로 초기화 |

| 표시 요소 | 의미 |
|-----------|------|
| 파란 원 (번호) | 각 드론 위치 (리더가 더 크게 표시) |
| 화살표 방향 | 드론 진행 방향 |
| ✕ 마커 + 점선 원 | 탐색 목표 및 궤도 반경 |
| 노란 ★ | 가상 사람 위치 |
| 격자 | 10 m 간격 |

### 6. 시스템 종료

**시스템 정지** 버튼을 누르거나 GCS 창을 닫으면 드론이 자동 착륙 후 전체 시스템이 종료됩니다.

---

## 대형(Formation) 종류

| 대형 | 옵션값 | 설명 |
|------|--------|------|
| V자 편대 | `v` | 리더 선두, 팔로워가 V자 배치 (기본값) |
| 종대 | `line` | 리더 선두, 팔로워가 일렬 종대 |
| 다이아몬드 | `diamond` | 마름모 형태 |
| 원형 | `circle` | 리더 중심, 팔로워가 원형 배치 |

---

## 속도 파라미터 체계

```
이륙/착륙 속도  →  PX4 기본값 사용 (MPC_TKO_SPEED=1.5 m/s, MPC_LAND_SPEED=0.7 m/s)
대형 형성 속도  →  팔로워가 대형 위치로 이동하는 속도 (ramp 알고리즘 적용)
탐색 이동 속도  →  탐색 목표까지 이동 속도 + 궤도 비행 속도
홈 복귀 속도    →  홈 복귀 시 이동 속도
```

> **탐색 이동 속도**는 궤도 비행 속도도 겸합니다.  
> 궤도 주기 = 2π × 탐색 반경 / 탐색 이동 속도 (자동 계산)

---

## 프로젝트 구조

```
px4-ros2-multi-drone-sim/
├── gcs.py                      # GCS GUI (PyQt5) — 시스템 제어 진입점
├── launch.py                   # 전체 시스템 런처
├── entrypoint.sh               # Docker 컨테이너 시작 스크립트
├── docker-compose.yml          # Docker 서비스 정의 (동적 생성)
├── Dockerfile                  # 컨테이너 이미지 빌드 파일
├── analyze_ulg.py              # 비행 로그 분석 유틸리티
├── scripts/
│   ├── leader_offboard.py      # 리더 드론 Offboard 제어
│   ├── follower_offboard.py    # 팔로워 드론 Offboard 제어
│   └── drone_monitor.py        # 드론 상태 모니터링 (ROS2 → JSON)
└── src/
    ├── px4_msgs/               # PX4 ROS2 메시지 타입 정의
    └── px4_ros_com/            # PX4 ROS2 통신 예제 패키지
```

---

## 아키텍처 개요

```
GCS (gcs.py)
  │  gcs_command.json (커맨드 파일)
  ▼
launch.py ──▶ Gazebo Classic (gzserver + gzclient)
  │
  ├──▶ px4_drone_0 (Docker)
  │      ├── MicroXRCEAgent (UDP 8888)
  │      ├── PX4 SITL instance=0
  │      └── leader_offboard.py
  │            ├── /fmu/in/trajectory_setpoint  (위치 + velocity feedforward)
  │            └── /swarm/setpoint/drone_N      (팔로워 목표 위치 발행)
  │
  └──▶ px4_drone_N (Docker)
         ├── MicroXRCEAgent (UDP 8888)
         ├── PX4 SITL instance=N
         └── follower_offboard.py
               └── /px4_N/fmu/in/trajectory_setpoint
```

---

## Gazebo World

| World | 설명 |
|-------|------|
| `forest` | 소나무 숲 (기본값) |
| `empty` | 빈 환경 |
| `yosemite` | 요세미티 지형 |
| `warehouse` | 창고 |

---

## 문제 해결

**Gazebo가 뜨지 않는 경우**
```bash
pkill -f gzserver; pkill -f gzclient
```

**컨테이너가 이미 실행 중인 경우**
```bash
docker compose down
```

**PX4가 Offboard 모드로 전환되지 않는 경우**
```bash
# DDS 토픽 확인
docker exec px4_drone_0 bash -c "source /opt/ros/humble/setup.bash && ros2 topic list"

# Gazebo TCP 포트 확인
ss -tlnH | grep 4560
```

**드론이 설정 속도로 비행하지 않는 경우**  
`leader_offboard.py`는 velocity feedforward를 사용합니다. GCS에서 탐색 이동 속도 / 홈 복귀 속도 값을 확인하세요.

---

## 라이선스

MIT License

---

## 환경 세팅 (최초 1회)

새 환경에서 처음 실행할 때 아래 순서대로 설치·빌드합니다.

### 1. 기본 패키지 설치

```bash
sudo apt update && sudo apt install -y \
  git curl wget python3-pip \
  build-essential cmake ninja-build \
  python3-colcon-common-extensions \
  python3-rosdep python3-vcstool
```

### 2. ROS2 Humble 설치

```bash
# ROS2 apt 저장소 등록
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
  http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo $UBUNTU_CODENAME) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list

sudo apt update && sudo apt install -y \
  ros-humble-desktop \
  ros-humble-gazebo-ros-pkgs \
  python3-colcon-common-extensions
```

### 3. Gazebo Classic 11 설치

```bash
sudo apt install -y gazebo libgazebo-dev
```

> ROS2 Humble과 함께 `ros-humble-gazebo-ros-pkgs`를 설치하면 Gazebo 11이 자동으로 설치됩니다.

### 4. PX4-Autopilot 클론 및 빌드

PX4 SITL 바이너리와 Gazebo 모델·플러그인이 필요합니다.

```bash
# 클론 (홈 디렉토리에)
cd ~
git clone https://github.com/PX4/PX4-Autopilot.git --recursive

# 의존성 설치
cd PX4-Autopilot
bash ./Tools/setup/ubuntu.sh

# Gazebo Classic SITL 빌드 (시간이 걸립니다)
make px4_sitl_default
```

빌드 완료 후 아래 경로가 존재해야 합니다:

```
~/PX4-Autopilot/build/px4_sitl_default/bin/px4
~/PX4-Autopilot/build/px4_sitl_default/build_gazebo-classic/   ← Gazebo 플러그인
~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/   ← 드론 모델
~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/worlds/   ← world 파일
```

### 5. Micro-XRCE-DDS-Agent 설치

PX4 ↔ ROS2 브리지 에이전트입니다.

```bash
pip3 install --user -U micro-xrce-dds-agent

# 또는 소스 빌드
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent && mkdir build && cd build
cmake .. && make -j$(nproc) && sudo make install
```

설치 확인:

```bash
MicroXRCEAgent --version
```

### 6. ROS2 워크스페이스 (px4_msgs) 빌드

```bash
mkdir -p ~/ws_px4_ros2/src
cd ~/ws_px4_ros2

# 이 프로젝트의 src 디렉토리를 복사하거나 심볼릭 링크
cp -r /path/to/px4-ros2-multi-drone-sim/src/px4_msgs src/
cp -r /path/to/px4-ros2-multi-drone-sim/src/px4_ros_com src/

# 빌드
source /opt/ros/humble/setup.bash
colcon build --symlink-install

# 설치 확인
source ~/ws_px4_ros2/install/setup.bash
ros2 pkg list | grep px4_msgs
```

### 7. Docker 설치

```bash
# Docker Engine 설치
curl -fsSL https://get.docker.com | sudo sh

# 현재 사용자를 docker 그룹에 추가 (sudo 없이 사용)
sudo usermod -aG docker $USER
newgrp docker
```

### 8. PyQt5 설치 (GCS GUI용)

```bash
pip3 install PyQt5
```

### 9. 이 저장소 클론

```bash
git clone https://github.com/tlsdygks/px4-ros2-multi-drone-sim.git
cd px4-ros2-multi-drone-sim
```

### 10. 환경 변수 확인

실행 전 아래 경로가 모두 존재하는지 확인합니다:

```bash
# PX4 바이너리
ls ~/PX4-Autopilot/build/px4_sitl_default/bin/px4

# Gazebo 플러그인
ls ~/PX4-Autopilot/build/px4_sitl_default/build_gazebo-classic/*.so | head -3

# Gazebo 모델
ls ~/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models/iris/

# ROS2 워크스페이스
ls ~/ws_px4_ros2/install/setup.bash
```

모두 존재하면 준비 완료입니다. `python3 gcs.py`로 실행하세요.

---

### 요약: 의존 경로

| 경로 | 내용 |
|------|------|
| `~/PX4-Autopilot` | PX4 빌드 디렉토리 (SITL 바이너리, Gazebo 모델·플러그인·world) |
| `~/ws_px4_ros2` | ROS2 워크스페이스 (px4_msgs 빌드 결과) |
| `/usr/local/bin/MicroXRCEAgent` | Micro-XRCE-DDS-Agent 바이너리 |
