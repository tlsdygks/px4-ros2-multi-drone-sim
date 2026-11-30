# Docker 컨테이너 PX4 SITL ↔ 호스트 Gazebo Classic 연결 구성 문서

## 개요

이 문서는 PX4 SITL(Software-In-The-Loop)을 Docker 컨테이너 내부에서 실행하고,
시뮬레이션 렌더링(Gazebo Classic)은 호스트 머신에서 실행하는 분리 아키텍처를 설명합니다.

```
┌──────────────────────────────────┐    ┌──────────────────────────────────────┐
│         Host Machine             │    │       Docker Container (px4_drone_0) │
│                                  │    │                                      │
│  ┌────────────────────────────┐  │    │  ┌─────────────────────────────────┐ │
│  │  Gazebo Classic            │  │    │  │  PX4 SITL                       │ │
│  │  (gzserver + gzclient)     │◄─┼────┼──│  (px4_sitl_default)             │ │
│  │  port: 11345               │  │    │  │  -i 0 (instance ID)             │ │
│  └────────────────────────────┘  │    │  └─────────────────────────────────┘ │
│                                  │    │                    │                  │
│  ┌────────────────────────────┐  │    │  ┌─────────────────────────────────┐ │
│  │  GCS (QGroundControl etc.) │  │    │  │  Micro-XRCE-DDS-Agent           │ │
│  │  MAVLink port: 18570/udp   │◄─┼────┼──│  udp4 port: 8888                │ │
│  └────────────────────────────┘  │    │  └─────────────────────────────────┘ │
│                                  │    │                    │                  │
│                                  │    │  ┌─────────────────────────────────┐ │
│                                  │    │  │  ROS2 Humble                    │ │
│                                  │    │  │  (px4_msgs, px4_ros_com)        │ │
│                                  │    │  │  ROS_DOMAIN_ID=0                │ │
│                                  │    │  └─────────────────────────────────┘ │
└──────────────────────────────────┘    └──────────────────────────────────────┘
         172.17.0.1 (docker0)                     172.17.0.x (px4_net bridge)
```

---

## 디렉터리 구조

```
/home/yohan/docker/px4_ros2/
├── Dockerfile          # 컨테이너 이미지 정의
├── docker-compose.yml  # 서비스 및 네트워크 설정
├── entrypoint.sh       # 컨테이너 시작 스크립트
├── src/
│   ├── px4_msgs/       # PX4 ROS2 메시지 정의
│   └── px4_ros_com/    # PX4-ROS2 통신 패키지
└── docs/
    └── docker-gazebo-setup.md  # 이 문서

/home/yohan/PX4-Autopilot/     # 호스트에 빌드된 PX4 (컨테이너에 마운트됨)
└── build/px4_sitl_default/
    ├── bin/px4            # PX4 SITL 바이너리
    └── etc/               # PX4 설정 파일
```

---

## 핵심 설계 원칙

### 1. Gazebo는 호스트에서, PX4는 컨테이너에서

| 구성 요소 | 실행 위치 | 이유 |
|---|---|---|
| Gazebo Classic (gzserver/gzclient) | **호스트** | GPU 접근, 디스플레이(X11) 필요 |
| PX4 SITL 바이너리 | **컨테이너** | 격리된 환경, 멀티 인스턴스 |
| Micro-XRCE-DDS-Agent | **컨테이너** | PX4와 ROS2 사이 브릿지 |
| ROS2 Humble | **컨테이너** | 개발 환경 격리 |

### 2. PX4 바이너리는 호스트에서 빌드 후 볼륨 마운트

컨테이너 안에서 PX4를 빌드하지 않고, 호스트에서 미리 빌드한 결과물을 마운트합니다.
이렇게 하면 이미지 크기가 줄고, 빌드 캐시를 호스트와 공유합니다.

```yaml
volumes:
  - /home/yohan/PX4-Autopilot:/PX4-Autopilot:rw
```

---

## 네트워크 구성

### Bridge 네트워크 (px4_net)

```yaml
networks:
  px4_net:
    driver: bridge
```

- 컨테이너 간 통신용 격리 네트워크
- 호스트 네트워크(`network_mode: host`)를 사용하지 않고 bridge 사용
- 호스트는 `172.17.0.1` (docker0 게이트웨이)로 컨테이너에서 접근 가능

### 호스트 Gazebo 접근

컨테이너 → 호스트 방향으로 두 가지 환경변수로 Gazebo 위치를 알려줍니다:

```yaml
environment:
  - GAZEBO_MASTER_URI=http://172.17.0.1:11345   # Gazebo Classic 마스터 URI
  - PX4_SIM_HOSTNAME=172.17.0.1                 # PX4가 연결할 시뮬레이터 호스트
```

| 변수 | 값 | 역할 |
|---|---|---|
| `GAZEBO_MASTER_URI` | `http://172.17.0.1:11345` | Gazebo Classic 마스터 서버 주소 |
| `PX4_SIM_HOSTNAME` | `172.17.0.1` | PX4 SITL이 TCP로 연결할 호스트 |

---

## 포트 매핑

```yaml
ports:
  - "18570:18570/udp"   # MAVLink GCS (QGroundControl 등)
  - "14580:14580/udp"   # MAVLink Offboard (MAVSDK 등)
  - "14540:14540/udp"   # MAVLink remote
```

| 포트 | 프로토콜 | 용도 | 계산식 (다중 드론) |
|---|---|---|---|
| 18570 | UDP | MAVLink → GCS | `18570 + DRONE_ID` |
| 14580 | UDP | MAVLink → Offboard 제어 | `14580 + DRONE_ID` |
| 14540 | UDP | MAVLink remote | 고정 |
| 8888  | UDP | DDS Agent (컨테이너 내부) | 고정 (외부 노출 안 함) |

---

## Dockerfile 상세

```dockerfile
FROM ubuntu:22.04
```

### 설치 구성 요소

1. **기본 의존성**
   - `build-essential`, `cmake`, `git`, `python3-pip`
   - GStreamer 라이브러리 (PX4 카메라 시뮬레이션용)
   - `python3-jinja2`, `python3-packaging`, `python3-toml`, `python3-numpy`
   - 네트워크 디버그 도구: `iputils-ping`, `iproute2`, `netcat`

2. **ROS2 Humble**
   - `ros-humble-desktop`
   - `ros-humble-rmw-fastrtps-cpp`
   - `python3-colcon-common-extensions`

3. **Micro-XRCE-DDS-Agent**
   - GitHub에서 소스 클론 후 빌드 (`/opt/micro_xrce`에 설치)
   - `MicroXRCEAgent` 바이너리가 `PATH`에 추가됨

4. **ROS2 워크스페이스 (`/ros2_ws`)**
   - `px4_msgs`: PX4 uORB 토픽을 ROS2 메시지로 변환한 패키지
   - `px4_ros_com`: PX4-ROS2 통신 유틸리티
   - `colcon build`로 빌드 후 `build/`, `log/` 디렉터리 삭제 (이미지 최적화)

### 환경변수 (이미지 레벨)

```dockerfile
ENV PATH="/opt/micro_xrce/bin:$PATH"
ENV LD_LIBRARY_PATH="/opt/micro_xrce/lib:$LD_LIBRARY_PATH"
```

---

## entrypoint.sh 상세

컨테이너 시작 시 다음 순서로 프로세스를 실행합니다:

### Step 1: 환경 초기화

```bash
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash

export ROS_DOMAIN_ID        # ROS2 도메인 분리
export GAZEBO_MASTER_URI    # 호스트 Gazebo 주소
export PX4_SYS_AUTOSTART    # PX4 기체 설정 번호
export PX4_GZ_MODEL         # Gazebo 모델 이름
```

### Step 2: Micro-XRCE-DDS-Agent 시작 (백그라운드)

```bash
MicroXRCEAgent udp4 -p 8888 &
```

PX4 uXRCE-DDS 클라이언트 ↔ ROS2 사이의 브릿지 역할.
UDP 포트 8888로 컨테이너 내부에서 대기합니다.

### Step 3: PX4 SITL 시작 (백그라운드)

```bash
./build/px4_sitl_default/bin/px4 \
    -i ${DRONE_ID} \       # 인스턴스 ID (다중 드론 지원)
    -d \                   # 데몬 모드
    ./build/px4_sitl_default/etc
```

- PX4_SYS_AUTOSTART=10015: Gazebo Classic용 iris 기체 설정
- PX4_SIM_HOSTNAME로 Gazebo TCP 연결

### Step 4: 대기 또는 커맨드 실행

```bash
if [ $# -gt 0 ]; then
    exec "$@"    # 추가 명령이 있으면 실행 (예: bash)
else
    wait $DDS_PID $PX4_PID   # 없으면 프로세스 종료 대기
fi
```

---

## docker-compose.yml 상세

### 공통 설정 템플릿 (YAML 앵커)

```yaml
x-drone-defaults: &drone-defaults
  build:
    context: .
    dockerfile: Dockerfile
  volumes:
    - /home/yohan/PX4-Autopilot:/PX4-Autopilot:rw
  networks:
    - px4_net
  restart: unless-stopped
```

`&drone-defaults` 앵커를 사용해 드론 수를 늘릴 때 중복 설정을 최소화합니다.

### drone_0 서비스 설정

```yaml
drone_0:
  <<: *drone-defaults
  container_name: px4_drone_0
  environment:
    - DRONE_ID=0
    - GAZEBO_MASTER_URI=${GAZEBO_MASTER_URI:-http://172.17.0.1:11345}
    - PX4_SIM_HOSTNAME=172.17.0.1
    - PX4_SYS_AUTOSTART=10015    # gazebo-classic iris quadrotor
    - PX4_GZ_MODEL=iris
    - ROS_DOMAIN_ID=0
```

| 환경변수 | 값 | 설명 |
|---|---|---|
| `DRONE_ID` | 0 | 인스턴스 ID, 포트 계산에 사용 |
| `GAZEBO_MASTER_URI` | http://172.17.0.1:11345 | 호스트 Gazebo 마스터 |
| `PX4_SIM_HOSTNAME` | 172.17.0.1 | PX4 TCP 연결 대상 |
| `PX4_SYS_AUTOSTART` | 10015 | iris 기체 (Gazebo Classic) |
| `PX4_GZ_MODEL` | iris | Gazebo 모델명 |
| `ROS_DOMAIN_ID` | 0 | ROS2 DDS 도메인 |

---

## 호스트 사전 준비 사항

### 1. PX4 빌드

```bash
cd /home/yohan/PX4-Autopilot
make px4_sitl_default
```

빌드 결과물이 없으면 컨테이너 시작 시 다음 오류가 발생하고 종료됩니다:
```
[ERROR] PX4 binary not found at /PX4-Autopilot/build/px4_sitl_default/bin/px4
```

### 2. Gazebo Classic 실행

호스트에서 Gazebo를 먼저 실행해야 PX4가 연결할 수 있습니다.

```bash
# 예시: PX4 제공 launch 스크립트 사용
cd /home/yohan/PX4-Autopilot
# run_gazebo.sh 또는 직접 gzserver 실행
```

Gazebo가 `11345` 포트에서 대기 중이어야 합니다.

### 3. Docker 네트워크 IP 확인

컨테이너에서 호스트로 접근하는 IP가 `172.17.0.1`인지 확인합니다:

```bash
# 호스트에서 확인
ip addr show docker0
# 또는
docker network inspect bridge | grep Gateway
```

기본값이 다를 경우 `docker-compose.yml`의 `GAZEBO_MASTER_URI`와 `PX4_SIM_HOSTNAME`을 수정합니다.

---

## 실행 방법

```bash
cd /home/yohan/docker/px4_ros2

# 1. 이미지 빌드
docker compose build

# 2. 컨테이너 실행
docker compose up -d

# 3. 로그 확인
docker compose logs -f drone_0

# 4. 컨테이너 내부 접속 (디버그)
docker exec -it px4_drone_0 bash

# 5. 종료
docker compose down
```

---

## 다중 드론 확장 방법

`docker-compose.yml`의 주석 처리된 `drone_1` 블록을 활성화하고 번호를 순서대로 증가시킵니다:

```yaml
drone_1:
  <<: *drone-defaults
  container_name: px4_drone_1
  environment:
    - DRONE_ID=1
    - GAZEBO_MASTER_URI=${GAZEBO_MASTER_URI:-http://172.17.0.1:11345}
    - PX4_SIM_HOSTNAME=172.17.0.1
    - PX4_SYS_AUTOSTART=10015
    - PX4_GZ_MODEL=iris
    - ROS_DOMAIN_ID=0
  ports:
    - "18571:18571/udp"   # MAVLink GCS  (18570 + 1)
    - "14581:14581/udp"   # MAVLink Offboard (14580 + 1)
    - "14541:14541/udp"   # MAVLink remote
```

각 드론은 `DRONE_ID`가 달라 독립적인 PX4 인스턴스를 가지며, 포트 충돌 없이 동작합니다.

---

## 통신 흐름 요약

```
[Gazebo Classic @ 호스트:11345]
        ↑ TCP (PX4_SIM_HOSTNAME=172.17.0.1)
[PX4 SITL @ 컨테이너]
        ↕ UDP localhost:8888 (uXRCE-DDS)
[Micro-XRCE-DDS-Agent @ 컨테이너]
        ↕ DDS (ROS_DOMAIN_ID=0)
[ROS2 Humble @ 컨테이너]
        → px4_msgs 토픽 퍼블리시/서브스크라이브

[PX4 SITL @ 컨테이너]
        → MAVLink UDP → 호스트:18570 → GCS
        → MAVLink UDP → 호스트:14580 → Offboard 제어
```

---

## 트러블슈팅

| 증상 | 원인 | 해결 방법 |
|---|---|---|
| PX4 binary not found | 호스트에서 PX4 빌드 안 됨 | `make px4_sitl_default` 실행 |
| Gazebo 연결 실패 | 호스트 Gazebo 미실행 또는 방화벽 | Gazebo 먼저 실행, `ufw allow 11345` |
| 172.17.0.1 응답 없음 | docker0 IP가 다름 | `ip addr show docker0`로 실제 IP 확인 후 환경변수 수정 |
| ROS2 토픽 안 보임 | DDS Agent 미연결 | `docker logs px4_drone_0`에서 DDS PID 확인 |
| MAVLink GCS 연결 안 됨 | 포트 매핑 문제 | `docker compose ps`로 포트 확인 |
