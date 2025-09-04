#!/usr/bin/env bash

# use the WORKDIR defined in the Dockerfile
SRC_DIRECTORY=/ros_ws
ROS_DISTRO=humble
# add robot_localization package
/ros2_install.sh robot_localization

# install engine
pip install ultralytics

mkdir -p /jetson-inference/data/networks/yolo11
cd /jetson-inference/data/networks/yolo11

yolo export model=yolo11n.pt format=onnx imgsz=640

/usr/src/tensorrt/bin/trtexec \
  --onnx=yolo11n.onnx \
  --saveEngine=yolo11n.engine \
  --fp16

cp /jetson-inference/data/networks/ssd_coco_labels.txt \
  /jetson-inference/data/networks/yolo11/labels.txt

# source the ROS installation
if ! source /ros_entrypoint.sh; then
  echo "Could not source /ros_entrypoint.sh, trying /opt/ros/$ROS_DISTRO/setup.bash"
  source /opt/ros/$ROS_DISTRO/setup.bash
fi

# build the nodes
cd $SRC_DIRECTORY
colcon build --symlink-install
