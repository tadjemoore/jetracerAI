# syntax=docker/dockerfile:1

FROM nvcr.io/nvidia/l4t-base:r36.2.0

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=foxy

RUN apt-get update && apt-get install -y software-properties-common && \
    add-apt-repository universe && add-apt-repository multiverse

# Install dev tools and ROS packages
RUN apt-get update && apt-get install -y\
    curl \
    gnupg2 \
    lsb-release

RUN && curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add - \
    && echo "deb http://packages.ros.org/ros2/ubuntu bionic main" > /etc/apt/sources.list.d/ros2-latest.list 

RUN apt-get update && apt-get install -y \
    build-essential \
    cmake \
    git \
    python3-pip \
    python3-rosdep \
    python3-argcomplete \
    wget \
    ca-certificates &&\
    ros-${ROS_DISTRO}-foxy-desktop \
    libasio-dev \
    libssl-dev \
    libwebsocketpp-dev \
    nlohman-json3-dev \
    python3-bson \
    python3-tornado \
    python3 twisted \
    python3-autobahn \
    && rm -rf /var/lib/apt/lists/*

#Upgrade pip, install colcon, vcstool
RUN python3 -m pip install --upgrade pip && \
    pip3 install colcon-common-extensions \
    vcstool

#Init rosdep
RUN rosdep init || true && rosdep update

#Create WS
WORKDIR /root/ros2_ws/src

#Clone rosbridge_suite/foxglove_bridge from source
RUN git clone -b ros2 https://github.com/RobotWebTools/rosbridge_suite.git && \
    git clone -b main https://github.com/foxglove/ros-foxglove-bridge.git

#Install dependencies for rosbridge
WORKDIR /root/ros2_ws

RUN rosdep install --from-paths src --ignore-src -r -y

#Build WS
RUN colcon build --symlink-install

#Source overlay by default
RUN echo "source /root/ros2_ws/install/setup.bash" >> ~/.bashrc

CMD [ "bash" ]