# syntax=docker/dockerfile:1

FROM nvcr.io/nvidia/l4t-ros:foxy

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=foxy \
    LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8

# Install dev tools and ROS packages
RUN apt-get update && apt-get install -y \
    python3-setuptools \
    python3-rosdep \
    python3-colcon-common-extensions \
    python3-pip \
    git \
    iproute2 \
    net-tools \
    locales \
    ros-${ROS_DISTRO}-rosbridge-server \
    ros-${ROS_DISTRO}-navigation2 \
    ros-${ROS_DISTRO}-nav2-bringup \
    ros-${ROS_DISTRO}-xacro \
    ros-${ROS_DISTRO}-joint-state-publisher-gui \
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-tf2-ros \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install pyserial

# git identity
RUN git config --global user.name "n1338495" \
    && git config --global user.email "N1338495@my.ntu.ac.uk" 

# Set up locale
RUN locale-gen en_US.UTF-8 \
    && update-locale LANG=en_US.UTF-8 LC_ALL=en_US.UTF-8

# rosdep update
RUN rosdep update

# Source ROS 2 setup
SHELL ["/bin/bash", "-c"]
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc

# Workspace
WORKDIR /ros2_ws
VOLUME /ros2_ws

CMD ["bash"]