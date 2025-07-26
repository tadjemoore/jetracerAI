# syntax=docker/dockerfile:1

FROM nvcr.io/nvidia/l4t-base:r32.6.1

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=foxy \
    LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8

# Install dev tools and ROS packages
RUN apt-get update && apt-get install -y \
    curl \
    gnupg2  \
    lsb-release \
    build-essential \
    python3-setuptools \
    python3-rosdep \
    python3-colcon-common-extensions \
    python3-pip \
    python3-vcstool \
    git \
    iproute2 \
    net-tools \
    x11-apps \
    mesa-utils \
    v4l-utils \
    locales \
    && rm -rf /var/lib/apt/lists/*

# Add ROS 2 apt repository
RUN curl -sSL http://repo.ros2.org/repos.key | apt-key add - && \
    echo "deb [arch=arm64 signed-by=/etc/apt/trusted.gpg] http://repo.ros2.org/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2-latest.list && \
    apt-get update && \
    apt-get install -y \
    ros-${ROS_DISTRO}-desktop \
    ros-${ROS_DISTRO}-rosbridge-server \
    ros-${ROS_DISTRO}-navigation2 \
    ros-${ROS_DISTRO}-nav2-bringup \
    ros-${ROS_DISTRO}-xacro \
    ros-${ROS_DISTRO}-joint-state-publisher-gui \
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-rviz2 \
    ros-${ROS_DISTRO}-demo-nodes-cpp \
    ros-${ROS_DISTRO}-v4l2-camera \
    && rm -rf /var/lib/apt/lists/* \
    && pip3 install pyserial

# Install foxglove
RUN apt-get update && apt-get install -y \
    && pip3 install foxglove-websocket 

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