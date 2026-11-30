# Gazebo FPV 카메라 설정 및 트러블슈팅

## 목표

drone_0에 FPV 카메라를 달아 호스트 ROS2에서 이미지 데이터를 수신한다.

---

## 구성

| 항목 | 내용 |
|------|------|
| drone_0 모델 | `iris_fpv_cam` (320×240, 30fps) |
| drone_1 모델 | `iris` (카메라 없음) |
| 카메라 ROS2 토픽 | `/camera/image_raw`, `/camera/camera_info` |
| 카메라 플러그인 | `libgazebo_ros_camera.so` (`fpv_cam.sdf` 내장) |

---

## 변경 사항

### 1. docker-compose.yml

drone_0의 `PX4_GZ_MODEL`을 `iris`에서 `iris_fpv_cam`으로 변경:

```yaml
# drone_0
- PX4_GZ_MODEL=iris_fpv_cam
```

### 2. run_gazebo.sh

`iris_0` 스폰 시 `iris_fpv_cam.sdf` 사용:

```bash
IRIS_FPV_SDF=.../models/iris_fpv_cam/iris_fpv_cam.sdf
gz model --spawn-file=$IRIS_FPV_SDF --model-name=iris_0 -x 0 -y 0 -z 0.1
```

---

## 실행 순서

```bash
# 1. Gazebo 실행 (호스트)
~/PX4-Autopilot/run_gazebo.sh

# 2. Docker 컨테이너 실행
sudo docker compose -f ~/docker/px4_ros2/docker-compose.yml up -d
```

**주의: Gazebo를 먼저 실행한 후 Docker를 켜야 한다.**

---

## 트러블슈팅

### 문제 1: `/camera/image_raw` 토픽이 안 보임

**원인:** docker-compose.yml의 `PX4_GZ_MODEL=iris`로 설정되어 카메라 없는 모델이 스폰됨.
**해결:** `PX4_GZ_MODEL=iris_fpv_cam`으로 변경 후 Gazebo 재시작.

---

### 문제 2: `gz model --spawn-file` 명령이 hang됨 ("An instance of Gazebo is not running")

**원인 1:** `GAZEBO_MASTER_URI=http://172.18.0.1:11345`로 설정된 상태에서 Docker가 꺼져 있으면 `172.18.0.1` 인터페이스가 존재하지 않아 연결 불가.
**해결:** 호스트 측 `run_gazebo.sh`에서 `GAZEBO_MASTER_URI=http://localhost:11345`로 변경. Docker 컨테이너는 `172.18.0.1:11345`를 그대로 사용 (gzserver는 모든 인터페이스에서 수신).

**원인 2:** `sleep 5`가 너무 짧아 gzserver가 준비되기 전에 `gz model`이 실행됨.
**해결:** `sleep 8`로 증가.

---

### 문제 3: Gazebo GUI(gzclient)가 안 뜸

**원인 1:** `gzclient`가 포그라운드로 실행되어 에러 메시지가 보이지 않음.
**해결:** `gzclient &`로 백그라운드 실행.

**원인 2:** `DISPLAY` 환경변수가 설정되지 않음.
**해결:** 스크립트에 `export DISPLAY=${DISPLAY:-:0}` 추가.

---

### 문제 4: 기존 프로세스가 남아 hang 유발

이전 실행이 비정상 종료된 경우 gzserver/gzclient/gz 프로세스가 남아 충돌 발생.

**해결:** 재실행 전 반드시 정리:
```bash
pkill -f gzserver; pkill -f gzclient; pkill -f "gz model"; sleep 2
```

---

## GAZEBO_MASTER_URI 설정 정리

| 위치 | 설정값 | 이유 |
|------|--------|------|
| `run_gazebo.sh` (호스트) | `http://localhost:11345` | 호스트에서 직접 gzserver 접속 |
| `docker-compose.yml` (컨테이너) | `http://172.18.0.1:11345` | Docker 브리지를 통해 호스트 gzserver 접속 |
