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
    && curl -fsSL https://deb.nodesource.com/setup_16.x | bash - && \
    apt-get install -y nodejs && \
    rm -rf /var/lib/apt/lists/*

# Check verions
RUN node -v && npm -v

# foxglove websocket
RUN npm install -g @foxglove/ws-bridge

COPY ./ros2_ws /ros2_ws
RUN bash -c "source /opt/ros/foxy/setup.sh && \
    cd /ros2_ws && \
    colcon build --symlink-install"

SHELL ["/bin/bash", "-c"]
RUN echo "source /opt/ros/foxy/setup.bash && source /ros2_ws/install/setup.bash" >> ~/.bashrc

CMD [ "/bin/bash" ]