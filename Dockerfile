# PX4 SITL + Micro-XRCE-DDS-Agent + ROS2 Humble
# Gazebo runs on the host; this container connects via GZ_IP.
FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble

# ─── Base dependencies ───────────────────────────────────────────────────────
RUN apt-get update && apt-get install -y \
    curl gnupg lsb-release \
    build-essential cmake git python3-pip \
    # PX4 SITL runtime deps
    libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
    gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-bad gstreamer1.0-plugins-ugly \
    libpulse-dev libasound2-dev \
    python3-jinja2 python3-packaging python3-toml python3-numpy \
    bc xxd \
    # networking tools (optional, useful for debug)
    iputils-ping iproute2 netcat \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install pymavlink

# ─── ROS2 Humble ─────────────────────────────────────────────────────────────
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
      -o /usr/share/keyrings/ros-archive-keyring.gpg && \
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
      http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
      > /etc/apt/sources.list.d/ros2.list && \
    apt-get update && apt-get install -y \
      ros-humble-desktop \
      ros-humble-rmw-fastrtps-cpp \
      python3-colcon-common-extensions \
      python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

# ─── Micro-XRCE-DDS-Agent ────────────────────────────────────────────────────
RUN git clone --depth 1 --recurse-submodules \
      https://github.com/eProsima/Micro-XRCE-DDS-Agent.git /tmp/micro_xrce && \
    cmake -S /tmp/micro_xrce -B /tmp/micro_xrce/build \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_INSTALL_PREFIX=/opt/micro_xrce && \
    cmake --build /tmp/micro_xrce/build --parallel $(nproc) && \
    cmake --install /tmp/micro_xrce/build && \
    rm -rf /tmp/micro_xrce

ENV PATH="/opt/micro_xrce/bin:$PATH"
ENV LD_LIBRARY_PATH="/opt/micro_xrce/lib:$LD_LIBRARY_PATH"

# ─── ROS2 workspace: px4_msgs + px4_ros_com ──────────────────────────────────
RUN mkdir -p /ros2_ws/src

COPY src/ /ros2_ws/src/

RUN . /opt/ros/humble/setup.sh && \
    cd /ros2_ws && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release && \
    rm -rf build log

# ─── Shell setup ─────────────────────────────────────────────────────────────
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "source /ros2_ws/install/setup.bash" >> /root/.bashrc && \
    echo "export LD_LIBRARY_PATH=/opt/micro_xrce/lib:\$LD_LIBRARY_PATH" >> /root/.bashrc

# ─── Entrypoint ──────────────────────────────────────────────────────────────
COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

WORKDIR /PX4-Autopilot
ENTRYPOINT ["/entrypoint.sh"]
