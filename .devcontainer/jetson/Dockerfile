FROM dustynv/ros:humble-desktop-l4t-r34.1.1

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_WORKSPACE=/ros2_ws

# Create workspace and clone foxglove_bridge
RUN mkdir -p ${ROS_WORKSPACE}/src
WORKDIR ${ROS_WORKSPACE}/src
RUN git clone https://github.com/foxglove/foxglove_bridge.git

# Install dependencies and build
WORKDIR ${ROS_WORKSPACE}
RUN apt-get update && apt-get install -y \
    python3-colcon-common-extensions \
    python3-pip \
    && rm -rf /var/lib/apt/lists/*

RUN /bin/bash -c ". /opt/ros/humble/setup.bash && \
    rosdep update && \
    rosdep install --from-paths src --ignore-src -r -y && \
    colcon build"

# Source the workspace on container start
RUN echo "source ${ROS_WORKSPACE}/install/setup.bash" >> /root/.bashrc