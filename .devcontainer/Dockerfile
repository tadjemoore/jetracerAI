# Dockerfile for ROS 2 Foxy on ARM64
FROM arm64v8/ros:foxy-ros-base

# set environment variables
ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=foxy

# Install essential tools and ROS 2 build tools
RUN rosdep init || echo "rosdep already initialized" && \
    apt-get update && apt-get install -y \
    python3-rosinstall \
    python3-rosinstall-generator \
    python3-wstool \
    python3-catkin-tools \
    python3-pyqt5 \
    python3-pyqt5.qtsvg \
    python3-qtconsole \
    python3-pyqt5.qtmultimedia \
    && rm -rf /var/lib/apt/lists/*
RUN apt-get update && apt-get install -y \
    python3-rosdep \
    build-essential \
    python3-colcon-common-extensions \
    python3-pip \
    python3-vcstool \
    git \
    curl \
    wget \
    lsb-release \
    gnupg2 \
    locales \
    sudo \
    nano \
    && rm -rf /var/lib/apt/lists/*

# GIT configuration
RUN apt-get update && apt-get install -y git && \
    git config --global user.name "N1338495" &&\
    git config --global user.email "N1338495@my.ntu.ac.uk"

# Set locale
RUN locale-gen en_US en_US.UTF-8 && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
ENV LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8  

# Source ROS 2 setup
SHELL [ "/bin/bash", "-c" ]
RUN echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc

# Create a workspace
WORKDIR /ros2_ws
COPY ./src ./src

# Install dependencies using rosdep
RUN apt-get update && rosdep update && \
    rosdep install --from-paths src --ignore-src -r -y

# Build the workspace
RUN source /opt/ros/$ROS_DISTRO/setup.bash && \
    colcon build --symlink-install

# Default command
CMD ["bash"]
