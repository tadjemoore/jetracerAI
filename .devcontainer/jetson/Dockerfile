FROM dustynv/ros:humble-desktop-l4t-r34.1.1

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    ROS_WORKSPACE=/ros2_ws

# Remove old keys, install tools, add new keys, install dependencies
RUN apt-key del F42ED6FBAB17C654 || true && \
    apt-key del 16FAAD7AF99A65E2 || true && \
    apt-get update && apt-get install -y curl gnupg2 lsb-release python3-colcon-common-extensions python3-vcstool python3-rosdep git wget && \
    rm -f /etc/apt/trusted.gpg.d/kitware.gpg /etc/apt/trusted.gpg.d/ros2.gpg && \
    curl -fsSL https://apt.kitware.com/keys/kitware-archive-latest.asc | gpg --dearmor -o /etc/apt/trusted.gpg.d/kitware.gpg && \
    curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key | gpg --dearmor -o /etc/apt/trusted.gpg.d/ros2.gpg && \
    apt-get update && \
    rm -rf /var/lib/apt/lists/*

# Create workspace and clone repos
RUN mkdir -p ${ROS_WORKSPACE}/src
WORKDIR ${ROS_WORKSPACE}

# Download ros2.repos and import all repos
RUN wget https://raw.githubusercontent.com/ros2/ros2/humble/ros2.repos && \
    vcs import src < ros2.repos

# Add foxglove_bridge manually
RUN git clone https://github.com/foxglove/foxglove_bridge.git src/foxglove_bridge

# Initialize rosdep and install dependencies (skip opencv since it's often broken on Jetson)
RUN rosdep update && \
    rosdep install --from-paths src --ignore-src -y --rosdistro ${ROS_DISTRO} --skip-keys "libopencv-dev"

# Build ROS2 workspace
RUN /bin/bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash && colcon build --symlink-install"

# Source the new workspace on container start
RUN echo "source ${ROS_WORKSPACE}/install/setup.bash" >> /root/.bashrc
