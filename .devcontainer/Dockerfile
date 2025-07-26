# Dockerfile for ROS 2 Foxy on ARM64
FROM arm64v8/ros:foxy

# set environment variables
ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=foxy \
    LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8 \
    ROS_DOMAIN_ID=0 \
    CYCLONEDDS_URI=file:///root/cyclonedds.xml \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp 

# Install dependencies
RUN apt-get update && apt-get install -y \
    python3-setuptools \
    python3-rosdep \
    python3-colcon-common-extensions \
    python3-pip \
    iproute2 \
    net-tools \
    locales \
    ros-${ROS_DISTRO}-turtlebot3-gazebo \
    ros-${ROS_DISTRO}-navigation2 \
    ros-${ROS_DISTRO}-nav2-bringup \
    ros-${ROS_DISTRO}-gazebo-ros-pkgs \
    ros-${ROS_DISTRO}-gazebo-ros \
    ros-${ROS_DISTRO}-gazebo-plugins \
    ros-${ROS_DISTRO}-xacro \
    ros-${ROS_DISTRO}-joint-state-publisher-gui \
    ros-${ROS_DISTRO}-robot-state-publisher \
    ros-${ROS_DISTRO}-rviz2 \
    mesa-utils \
    libgl1-mesa-glx \
    x11-apps \
    ros-${ROS_DISTRO}-demo-nodes-cpp \
    ros-${ROS_DISTRO}-image-tools \
    ros-${ROS_DISTRO}-v4l2-camera \
    ros-${ROS_DISTRO}-tf2-ros \
    ros-${ROS_DISTRO}-rosbridge-server \
    ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    git \
    && rm -rf /var/lib/apt/lists/*

# GIT configuration
RUN git config --global user.name "N1338495" &&\
    git config --global user.email "N1338495@my.ntu.ac.uk"

# Set locale
RUN locale-gen en_US en_US.UTF-8 && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8

# Install python packages
RUN pip3 install pyserial

# rosdep init
RUN rosdep update

# Source ROS 2 setup
SHELL [ "/bin/bash", "-c" ]
RUN echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc

# Create a workspace
WORKDIR /ros2_ws
VOLUME /ros2_ws

# Default command
CMD ["bash"] \
    [ "ros2", "run", "cyclonedds", "ddsdiscovery"]
