# #!/usr/bin/env bash
# Example usage:
# ./map.sh /your/custom/map/directory

# map_directory="${1:-/Car/ros2_ws/src/jetracer_ros/src/maps}"
map_directory="${1:-/data/maps/office}"
mkdir -p "$map_directory"
ros2 run nav2_map_server map_saver_cli -f "$map_directory"

echo "Map saved to $map_directory"