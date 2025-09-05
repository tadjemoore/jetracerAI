# #!/usr/bin/env bash
# Example usage:
# ./map.sh /your/custom/map/directory

# map_directory="${1:-/Car/ros2_ws/src/jetracer_ros/src/maps}"
map_directory="${1:-/data/maps/office}"
mkdir -p "$map_directory"

file_prefix="$map_directory/map"
ros2 run nav2_map_server map_saver_cli -f "$file_prefix"

# mkdir -p /Car/ros2_ws/maps
# cp /Car/ros2_ws/src/jetracer_ros/src/maps.pgm /Car/ros2_ws/maps/office_map.pgm 
# cp /Car/ros2_ws/src/jetracer_ros/src/maps.yaml /Car/ros2_ws/maps/office_map.yaml 
# sed -i 's|maps.pgm|office_map.pgm|' /Car/ros2_ws/maps/office_map.yaml 

echo "Map saved to $map_directory"