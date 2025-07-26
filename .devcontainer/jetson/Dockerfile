# syntax=docker/dockerfile:1

FROM nvidiajetson/l4t-ros2-foxy-pytorch:r32.5

ENV ROS_DOMAIN_ID=0 \
    ROS_NAMESPACE=jetson \
    ROS_PYTHON_VERSION=3

# Install dev tools and ROS packages
RUN apt-get update && apt-get install -y\
    curl \
    gnupg2 \
    ca-certificates \
    build-essential \
    ros-foxy-foxglove-bridge &&\
    rm -rf /var/lib/apt/lists/*

COPY ./ros2_ws /ros2_ws
RUN bash -c "source /opt/ros/foxy/setup.sh && \
    cd /ros2_ws && \
    colcon build --symlink-install"

SHELL ["/bin/bash", "-c"]
RUN echo "source /opt/ros/foxy/setup.bash && source /ros2_ws/install/setup.bash" >> ~/.bashrc

CMD [ "/bin/bash" ]