# #!/usr/bin/env bash
# Example usage:
# ./map.sh /your/custom/map/directory

# map_directory="${1:-/Car/ros2_ws/src/jetracer_ros/src/maps}"
map_directory="${1:-/jetson-inference/data/maps/office}"
mkdir -p "$map_directory"
ros2 run nav2_map_server map_saver_cli -f "$map_directory"

ros2 launch jetracer_ros jetracer_map.launch.py

echo "Map saved to $map_directory"