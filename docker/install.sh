#!/usr/bin/env bash

# use the WORKDIR defined in the Dockerfile
SRC_DIRECTORY=/ros_ws
ROS_DISTRO=humble

# source the ROS installation
if ! source /ros_entrypoint.sh; then
  echo "Could not source /ros_entrypoint.sh, trying /opt/ros/$ROS_DISTRO/setup.bash"
  source /opt/ros/$ROS_DISTRO/setup.bash
fi

# build the nodes
cd $SRC_DIRECTORY
colcon build --packages-select jetracer_ros pedestrian_fusion
