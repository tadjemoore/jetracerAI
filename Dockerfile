# Use a base ROS 2 image (e.g., Foxy, Humble, Iron)
# FROM osrf/ros:humble-desktop
ARG BASE_IMAGE=nvcr.io/nvidia/l4t-pytorch:r32.4.3-pth1.6-py3
FROM ros_base:r36.4.tegra-aarch64-cu126-22.04

ENV DEBIAN_FRONTEND=noninteractive
ENV SHELL /bin/bash

# Set up a workspace
WORKDIR /ros_ws

# Copy your source code to the container
COPY ./ros2_ws/src /ros_ws/src
COPY ./ros2_ws/src/jetracer_ros/config/nav2_params.yaml /Car/ros2_ws/src/jetracer_ros/config/nav2_params.yaml

# Copy the deployment script to the container and run it.
COPY docker/install.sh /tmp/jetracer_install.sh
RUN chmod +x /tmp/jetracer_install.sh && /tmp/jetracer_install.sh

# Copy the mapping script to the container
COPY docker/step1_jetracer.sh /step1_map.sh
RUN chmod +x /step1_map.sh

# Copy teleop script to the container
COPY docker/step2_teleop.sh /step2_teleop.sh
RUN chmod +x /step2_teleop.sh

# Copy the save map script to the container
COPY docker/step3_save.sh /step3_save.sh
RUN chmod +x /step3_save.sh


# This will source the container so it is ready to accept ros2 commands.
COPY docker/entrypoint.sh /jetracer_entrypoint.sh
RUN chmod +x /jetracer_entrypoint.sh
ENTRYPOINT ["/jetracer_entrypoint.sh"]

# These are commands to run the application
# CMD ["ros2", "run", "your_package_name", "your_node_executable"]
# CMD ["ros2", "launch", "jetracer_ros", "jetracer.launch.py"]

# Use this command if you just want to get a shell
# you can also override the CMD instruction from the docker run command
# docker run -it --rm <image_name> /bin/bash
CMD [ "/bin/bash" ]
