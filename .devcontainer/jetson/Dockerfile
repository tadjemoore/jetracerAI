FROM dustynv/ros:humble-desktop-l4t-r34.1.1

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=humble \
    ROS_WORKSPACE=/ros2_ws

# Install curl, gnupg2, lsb-release and clean old keys, add new keys correctly
RUN apt-get update && apt-get install -y curl gnupg2 lsb-release wget git && \
    apt-key del F42ED6FBAB17C654 || true && \
    apt-key del 16FAAD7AF99A65E2 || true && \
    rm -f /etc/apt/trusted.gpg.d/kitware.gpg /etc/apt/trusted.gpg.d/ros2.gpg && \
    export GNUPGHOME="$(mktemp -d)" && \
    curl -fsSL https://apt.kitware.com/keys/kitware-archive-latest.asc | gpg --dearmor > /etc/apt/trusted.gpg.d/kitware.gpg && \
    curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | gpg --dearmor > /etc/apt/trusted.gpg.d/ros2.gpg && \
    rm -rf "$GNUPGHOME" && \
    apt-get update

# Install extra build tools
RUN apt-get install -y \
    python3-colcon-common-extensions \
    python3-vcstool \
    python3-rosdep && \
    rm -rf /var/lib/apt/lists/*

# Setup ROS workspace
RUN mkdir -p ${ROS_WORKSPACE}/src
WORKDIR ${ROS_WORKSPACE}

# Download ROS2 repos file and import with vcs tool
RUN wget https://raw.githubusercontent.com/ros2/ros2/humble/ros2.repos && \
    vcs import src < ros2.repos

# Clone foxglove_bridge into workspace src
RUN git clone https://github.com/foxglove/foxglove_bridge.git src/foxglove_bridge

# Update rosdep and install dependencies except libopencv-dev
RUN rosdep update && \
    rosdep install --from-paths src --ignore-src -y --rosdistro ${ROS_DISTRO} --skip-keys "libopencv-dev"

# Build the workspace with colcon
RUN /bin/bash -c ". /opt/ros/${ROS_DISTRO}/setup.bash && colcon build --symlink-install"

# Source workspace setup on container start
RUN echo "source ${ROS_WORKSPACE}/install/setup.bash" >> /root/.bashrc
