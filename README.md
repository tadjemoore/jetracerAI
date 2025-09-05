# Car
## Overview

This project addresses the gap by developing a pedestrian-aware autonomous navigation system that combines multi-sensor fusion with real-time machine learning, implemented using the ROS 2 along with Nav2. The system aims to improve perception, localization, and decision-making in dynamic environments, contributing to safe and more intelligent autonomous mobility. 
This project hypothesizes that integrating multi-sensor fusion with real-time machine learning on edge computing platforms can significantly enhance autonomous navigation performance in pedestrian-dense environments, improving both safety and adaptability.

## Features

- Pedestrian Detection
- Multi-Sensor Fusion
- Nav2 Framework
- Built on ROS 2 Humble

## Installation

```bash
git clone https://olympus.ntu.ac.uk/N1338495/Car.git
cd Car/ros2_ws
```

## Usage

Create Docker Image
```
docker/build.sh <<image tag>>
```
To run the image
```
docker/run.sh <<image tag>>
```
To map an environment
```
cd /
./step1_map.sh
```
Find running container, use in new terminal
```
docker ps -a
```
Run teleop in the new terminal
```
docker exec -it <<container name>> /bin/bash
source /ros_entrypoint.sh
cd /
./step2_teleop.sh
```
note - visualization of mapping can be used with Foxglove if desired, may work with RVIZ but unsure
make sure to keep foxglove running in a seperate terminal
```
ros2 launch foxglove_bridge foxglove_bridge_launch.xml
```

after environment has been mapped ctrl + c the teleop terminal and run
```
./step3_save.sh
```
note - step 3 may need to be done twice if map_saver doesn't fails to spin map subscription
after step 3 is successfully run, stop the terminal with the mapping running
after stop run
```
ros2 launch jetracer_ros jetracer.launch.py
```
this will start the program



Refer to the documentation for usage examples and API details.

## Contributing

Contributions are welcome! Please open issues or submit pull requests for improvements.
This project was built as a research project and will lose support September 5, 2025.
Although questions and issues can still be addressed to tadje.moore@gmail.com

## Resources
- Nav2: https://github.com/ros-navigation/navigation2
- Slam Toolbox: https://github.com/SteveMacenski/slam_toolbox
- Jetson-Containers: https://github.com/dusty-nv/jetson-containers
- Jetson-Inference: https://github.com/dusty-nv/jetson-inference
- Waveshare Jetracer: https://github.com/waveshare/jetracer_ros
