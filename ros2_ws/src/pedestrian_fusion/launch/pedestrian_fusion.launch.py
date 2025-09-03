from os import name
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Include the pedestrian fusion node - now doing vision-only detection internally
    pedestrian_fusion_node = Node(
        package='pedestrian_fusion',
        executable='pedestrian_fusion_node',
        name='pedestrian_fusion_node',
        output='screen'
        # No topic remappings needed - processing camera input directly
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
        name="base_to_laser",
        arguments=[
        "--x", "0", "--y", "0", "--z", "0.15",
            "--roll", "0.0", "--pitch", "0", "--yaw", "3.14159",
            "--frame-id", "base_link",
            "--child-frame-id", "laser_frame"
        ],
        output="screen"
    )

    # Camera transform - align with base_link coordinate system
    # X=forward, Y=left/right, Z=up (same as base_link)
    # No rotation needed - camera frame matches base_link frame exactly
    tf2_camera_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_camera",
        arguments=[
            "--x", "0.1", "--y", "0", "--z", "0.05",
            "--roll", "0.0", "--pitch", "0", "--yaw", "3.14159",
            "--frame-id", "base_link",
            "--child-frame-id", "camera_link"
        ],
        output="screen"
    )

    tf2_map_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_broadcaster",
        arguments=["0","0","0","0","0","0.0","map","base_footprint"],
        output="screen"
    )

    tf2_base_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_broadcaster",
        arguments=["0","0","0","0","0","0","base_footprint","base_link"],
        output="screen"
    )

    return LaunchDescription([
        pedestrian_fusion_node,
        usb_camera_node,
        rplidar_node,
        tf2_laser_node,
        tf2_camera_node,
        tf2_map_node,
        tf2_base_node,
        # Now using both camera and LiDAR for sensor fusion
    ])