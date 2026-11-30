#!/bin/bash
set -e

# ─── Source ROS2 and workspace ───────────────────────────────────────────────
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash

# ─── Environment ─────────────────────────────────────────────────────────────
DRONE_ID=${DRONE_ID:-0}
GAZEBO_MASTER_URI=${GAZEBO_MASTER_URI:-http://172.17.0.1:11345}   # host Gazebo Classic master
PX4_SYS_AUTOSTART=${PX4_SYS_AUTOSTART:-10015}  # 10015 = gazebo-classic iris
PX4_GZ_MODEL=${PX4_GZ_MODEL:-iris}
ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}

DDS_PORT=8888
MAVLINK_GCS_PORT=$((18570 + DRONE_ID))
MAVLINK_OFFBOARD_PORT=$((14580 + DRONE_ID))

export ROS_DOMAIN_ID
export GAZEBO_MASTER_URI
export PX4_SYS_AUTOSTART
export PX4_GZ_MODEL

echo "============================================"
echo " PX4-ROS2 Container"
echo " DRONE_ID        : ${DRONE_ID}"
echo " GAZEBO_MASTER_URI: ${GAZEBO_MASTER_URI}"
echo " PX4 model       : ${PX4_GZ_MODEL} (autostart=${PX4_SYS_AUTOSTART})"
echo " MAVLink GCS     : ${MAVLINK_GCS_PORT}/udp"
echo " MAVLink Offboard: ${MAVLINK_OFFBOARD_PORT}/udp"
echo " DDS Agent port  : ${DDS_PORT}/udp (localhost)"
echo " ROS_DOMAIN_ID   : ${ROS_DOMAIN_ID}"
echo "============================================"

# ─── 0) 네트워크 안정화 대기 (Docker 브리지 신규 생성 시 iptables 지연 대응) ──────
SIM_HOST=$(echo "${PX4_SIM_HOSTNAME:-172.18.0.1}")
echo "[Init] 호스트 연결 대기: ${SIM_HOST}"
for i in $(seq 1 15); do
    if ping -c1 -W1 "${SIM_HOST}" >/dev/null 2>&1; then
        echo "[Init] 호스트 연결 확인 (${i}초)"
        break
    fi
    echo "[Init] 대기 중... (${i}초)"
    sleep 1
done

# ─── 1) Micro-XRCE-DDS-Agent (background) ────────────────────────────────────
MicroXRCEAgent udp4 -p ${DDS_PORT} &
DDS_PID=$!
echo "[DDS Agent] PID=${DDS_PID} listening on :${DDS_PORT}"
sleep 2

# ─── 1.5) Gazebo TCP 시뮬레이터 포트 대기 ────────────────────────────────────
# PX4 SITL은 Gazebo 플러그인의 TCP 서버(4560+instance)에 클라이언트로 접속함.
# 포트가 열리기 전에 PX4가 시작되면 연결 실패 → ARM 불가 상태가 됨.
SIM_TCP_PORT=$((4560 + DRONE_ID))
echo "[Init] Gazebo TCP 포트 대기: ${SIM_HOST}:${SIM_TCP_PORT}"
for i in $(seq 1 30); do
    # ss로 LISTEN 상태만 확인 (TCP 연결 없이) — nc -z는 mavlink 플러그인 상태를 깨뜨림
    if ss -tlnH 2>/dev/null | awk '{print $4}' | grep -q ":${SIM_TCP_PORT}$"; then
        echo "[Init] Gazebo TCP 포트 준비됨 (${i}초)"
        break
    fi
    echo "[Init] 대기 중... port=${SIM_TCP_PORT} (${i}초)"
    sleep 1
done

# ─── 2) PX4 SITL (background) ─────────────────────────────────────────────────
if [ ! -f /PX4-Autopilot/build/px4_sitl_default/bin/px4 ]; then
    echo "[ERROR] PX4 binary not found at /PX4-Autopilot/build/px4_sitl_default/bin/px4"
    echo "        Build PX4 on host first: cd PX4-Autopilot && make px4_sitl_default"
    exit 1
fi

cd /PX4-Autopilot
./build/px4_sitl_default/bin/px4 \
    -i ${DRONE_ID} \
    -d \
    ./build/px4_sitl_default/etc &
PX4_PID=$!
echo "[PX4 SITL] PID=${PX4_PID} instance=${DRONE_ID}"

# ─── Wait / pass through ──────────────────────────────────────────────────────
# If a command was passed (e.g. bash), run it; otherwise wait for all processes.
if [ $# -gt 0 ]; then
    exec "$@"
else
    wait $DDS_PID $PX4_PID
fi
