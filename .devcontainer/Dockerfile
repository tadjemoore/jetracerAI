# Dockerfile for ROS 2 Foxy on ARM64
FROM arm64v8/ros:foxy

# set environment variables
ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=foxy

# Install dependencies
RUN apt-get update && apt-get install -y \
    python3-setuptools \
    python3-rosdep \
    python3-colcon-common-extensions \
    python3-pip \
    ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    ros-${ROS_DISTRO}-rmw-cyclonedds-python \
    ros-${ROS_DISTRO}-demo-nodes-cpp \
    ros-${ROS_DISTRO}-demo-nodes-python \
    && rm -rf /var/lib/apt/lists/*

# GIT configuration
RUN apt-get update && apt-get install -y git && \
    git config --global user.name "N1338495" &&\
    git config --global user.email "N1338495@my.ntu.ac.uk"

# # Set locale
# RUN locale-gen en_US en_US.UTF-8 && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
# ENV LANG=en_US.UTF-8 \
#     LC_ALL=en_US.UTF-8  

# Install python packages
RUN pip3 install pyserial

# rosdep init
RUN rosdep init || true \
    && rosdep update

# CycloneDDS configuration
RUN mkdir -p /etc/cyclonedds
COPY cyclonedds.xml /etc/cyclonedds/cyclonedds.xml
ENV CYCLONEDDS_URI=file:///etc/cyclonedds/cyclonedds.xml
ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV ROS_DOMAIN_ID=0

# Source ROS 2 setup
SHELL [ "/bin/bash", "-c" ]
RUN echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> ~/.bashrc

# Create a workspace
WORKDIR /ros2_ws
VOLUME /ros2_ws

# Default command
CMD ["bash"]
