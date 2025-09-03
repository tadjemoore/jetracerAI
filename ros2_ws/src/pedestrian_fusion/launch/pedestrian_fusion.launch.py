from os import name
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pedestrian_fusion_node = Node(
        package='pedestrian_fusion',
        executable='pedestrian_fusion_node',
        name='pedestrian_fusion_node',
        parameters=[{
            'avoidance_enabled': True,
            'vehicle_max_speed': 1.0,
            'avoidance_update_rate': 20.0,
            'safe_distance':2.0,
            'emergency_stop_distance': 0.8,
            'max_deceleration': 3.0,
            'lateral_avoidance_gain': 1.5,
            'nms_threshold': 0.4,
            'incremental_goals_enabled': True,
            'incremental_goal_distance': 3.0,
            'scan_angle_range': 90.0,
            'goal_publish_interval': 8.0
        }],
        output='screen'
    )

    usb_camera_node = Node(
        package="v4l2_camera",
        executable="v4l2_camera_node",
        name="usb_camera",
        parameters=[{
            'video_device': '/dev/video0',
                'image_size': [640, 480],
                'frame_rate': 30.0,
                'camera_frame_id': 'camera_link'
            }],
            output="screen"
        )

    # RPLiDAR A1 node for pedestrian leg detection
    rplidar_node = Node(
        package="rplidar_ros",
        executable="rplidar_node",
        name="rplidar",
        parameters=[{
            'serial_port': '/dev/ttyACM1',  # Adjust based on your connection
            'frame_id': 'laser_frame',
            'inverted': False,
            'angle_compensate': True
        }],
        output="screen"
    )

    tf2_laser_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="laser_broadcaster",
        arguments=["0","0","0.15","0.0","0","3.14159","base_link","laser_frame"],
        output="screen"
    )

    # Camera transform - align with base_link coordinate system
    # X=forward, Y=left/right, Z=up (same as base_link)
    # No rotation needed - camera frame matches base_link frame exactly
    tf2_camera_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="camera_broadcaster",
        arguments=["0.1","0","0.05","0.0","0","3.14159","base_link","camera_link"],
        output="screen"
    )

    tf2_base_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_broadcaster",
        arguments=["0","0","0","0","0","0","base_footprint","base_link"],
        output="screen"
    )

    tf2_map_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_broadcaster",
        arguments=["0","0","0","0","0","0.0","map","base_footprint"],
        output="screen"
    )


    return LaunchDescription([
        tf2_map_node,
        tf2_base_node,
        tf2_laser_node,
        tf2_camera_node,
        rplidar_node,
        usb_camera_node,
        pedestrian_fusion_node,
        # Now using both camera and LiDAR for sensor fusion
    ])