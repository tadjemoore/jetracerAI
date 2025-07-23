from launch import LaunchDescription
from launch_ros.actions import Node

TODO = "code quality  \
        resolve so its easier to add new nodes"

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='jetbot_sensors',
            executable='imu_sensor_node',
            name='imu_sensor_node',
            output='screen'
        ),
        Node(
            package='jetbot_sensors',
            executable='battery_monitor_node',
            name='battery_monitor_node',
            output='screen'
        ),
        Node(
            package='jetbot_sensors',
            executable='wheel_encoder_node',
            name='wheel_encoder_node',
            output='screen'
        ),
        Node(
            package='jetbot_sensors',
            executable='oled_display_node',
            name='oled_display_node',
            output='screen'
        ),
        Node(
            package='jetbot_sensors',
            executable='csi_camera_node',
            name='csi_camera_node',
            output='screen'
        ),
        Node(
            package='jetbot_sensors',
            executable='lidar_node',
            name='lidar_node',
            output='screen'
        ),
    ])