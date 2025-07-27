FROM dustynv/ros:humble-desktop-l4t-r34.1.1

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    ROS_WORKSPACE=/ros2_ws

# Remove old keys first (ROS + Kitware)
RUN apt-key del F42ED6FBAB17C654 || true && \
    apt-key del 16FAAD7AF99A65E2 || true

# Install curl & gnupg to fetch new keys
RUN apt-get update && apt-get install -y curl gnupg2 lsb-release

# Refresh GPG keys for ROS + Kitware
RUN apt-get update && apt-get install -y curl gnupg2 lsb-release && \
    curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | apt-key add - && \
    curl -sSL https://apt.kitware.com/keys/kitware-archive-latest.asc | apt-key add -

# Install extra build tools
RUN apt-get update && apt-get install -y \
    python3-colcon-common-extensions \
    python3-vcstool \
    python3-rosdep \
    git \
    && rm -rf /var/lib/apt/lists/*

# Create workspace
RUN mkdir -p ${ROS_WORKSPACE}/src
WORKDIR ${ROS_WORKSPACE}

# Clone the full Humble source repos (for rebuilding or overriding packages)
RUN wget https://raw.githubusercontent.com/ros2/ros2/humble/ros2.repos
RUN vcs import src < ros2.repos

# Add foxglove_bridge
RUN git clone https://github.com/foxglove/foxglove_bridge.git src/foxglove_bridge

# Install dependencies
RUN rosdep update
RUN rosdep install --from-paths src --ignore-src -y --rosdistro ${ROS_DISTRO} --skip-keys "libopencv-dev"

# Build workspace (source overlay)
RUN /bin/bash -c ". /opt/ros/${ROS_DISTRO}/setup.bash && \
    cd ${ROS_WORKSPACE} && \
    colcon build --symlink-install"

# Source new workspace on container start
RUN echo "source ${ROS_WORKSPACE}/install/setup.bash" >> /root/.bashrc