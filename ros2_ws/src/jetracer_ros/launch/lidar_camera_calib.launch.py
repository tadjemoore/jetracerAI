from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.0"),
        DeclareLaunchArgument("roll", default_value="0.0"),
        DeclareLaunchArgument("pitch", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="lidar_to_camera_tf",
            arguments=[
                LaunchConfiguration("x"),
                LaunchConfiguration("y"),
                LaunchConfiguration("z"),
                LaunchConfiguration("roll"),
                LaunchConfiguration("pitch"),
                LaunchConfiguration("yaw"),
                "lidar_frame",  # Source frame
                "camera_link"  # Target frame
            ]
        ),
        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="usb_camera",
            parameters=[{
                'video_device': '/dev/video0',
                'image_size': [640, 480],
                'frame_rate': 30.0,
                'image_transport': 'compressed',
            }],
            output="screen"
        ),
        Node(
            package="rplidar_ros",
            executable="rplidar_node",
            name="rplidar",
            parameters=[{
                'serial_port': '/dev/ttyACM1',
                'frame_id': 'laser'
            }],
            output="screen"
        ),
    ])