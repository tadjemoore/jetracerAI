# syntax=docker/dockerfile:1

FROM dustynv/ros:humble-desktop-l4t-r32.7.1

WORKDIR /root/ros2_ws/src

RUN git clone -b main https://github.com/foxglove/ros-foxglove-bridge.git

WORKDIR /root/ros2_ws
RUN rosdep update && rosdep install --from-paths src --ignore-src -r -y

RUN colcon build --symlink-install

RUN echo "source /root/ros2_ws/isntall/setup.bash" >> ~/.bashrc