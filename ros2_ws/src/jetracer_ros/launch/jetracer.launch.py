from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package="jetracer_ros",
            executable="jetracer_node",
            name="jetracer",
            parameters=[{
                'port_name': '/dev/ttyACM0',
                'publish_odom_transform': True,
                'linear_correction': 1.0,
                'coefficient_a': -0.016073,
                'coefficient_b': 0.176183,
                'coefficient_c': -23.428084,
                'coefficient_d': 1500.0
            }],
            output="screen"
        ),
        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="usb_camera",
            parameters=[{
                'video_device': '/dev/video0',
                'image_size': [640, 480],
                'frame_rate': 30.0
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
        Node(
            package="slam_toolbox",
            executable="sync_slam_toolbox_node",
            name="slam_toolbox",
            output="screen",
            parameters=[{
                "use_sim_time": False
            }]
        ),
        Node(
            package="nav2_bringup",
            executable="bringup_launch.py",
            name="nav2_bringup",
            output="screen",
            parameters=[{
                "use_sim_time": False
            }]
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="laser_broadcaster",
            arguments=["0","0","0.1","0","0","0","base_link","laser"],
            output="screen"
        )
    ])