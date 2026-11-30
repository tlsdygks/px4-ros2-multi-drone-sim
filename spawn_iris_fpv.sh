#!/bin/bash
MODEL_PATH=/home/yohan/PX4-Autopilot/Tools/simulation/gazebo-classic/sitl_gazebo-classic/models
SDF_FILE=$MODEL_PATH/iris_fpv_cam/iris_fpv_cam.sdf

export GAZEBO_MODEL_PATH=$MODEL_PATH:$GAZEBO_MODEL_PATH

ros2 run gazebo_ros spawn_entity.py \
  -file $SDF_FILE \
  -entity iris_0 \
  -x 0 -y 0 -z 0.1
