# syntax=docker/dockerfile:1

FROM nvidiajetson/l4t-ros2-foxy-pytorch:r32.6.1

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=foxy

# Install dev tools and ROS packages
RUN apt-get update && apt-get install -y\
    curl \
    gnupg2 \
    lsb-release \
    build-essential \
    cmake \
    git \
    python3-pip \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-argcomplete \
    python3-vcstool \
    wget \
    ca-certificates \
    ros-foxy-foxglove-bridge &&\
    rm -rf /var/lib/apt/lists/*

#ROS GPG key
RUN curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | apt-key add- \
    echo "deb [arch=arm64] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2-latest.list

#Install ROS 2 Foxy
RUN apt-get update && apt-get install -y \
    ros-foxy-ros-core \
    && rm -rf /var/lib/apt/lists/*

#Source ROS
SHELL ["/bin/bash", "-c"]
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> ~/.bashrc

#Create WS
WORKDIR /root/ros2_ws
RUN mkdir -p src

#Clone rosbridge_suite/foxglove_bridge from source
RUN cd src && \
    git clone -b ros2 https://github.com/RobotWebTools/rosbridge_suite.git && \
    git clone -b main https://github.com/foxglove/ros-foxglove-bridge.git

#Install python dependencies for rosbridge
RUN pip3 install tornado twisted

#Build WS
RUN . /opt/ros/${ROS_DISTRO}/setup.bash && colcon build --symlink-install

#Source overlay by default
RUN echo "source /root/ros2_ws/install/setup.bash" >> ~/.bashrc

CMD [ "bash" ]