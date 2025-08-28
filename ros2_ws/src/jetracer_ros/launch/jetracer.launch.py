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
                'frame_id': 'laser',
                'serial_baudrate': 115200,
                'inverted': False,
                'angle_compensate': True
            }],
            output="screen"
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="laser_broadcaster",
            arguments=["0","0","0.15","3.14","0","0","/base_footprint","/laser"],
            output="screen"
        ),
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            parameters=[{
                'use_sim_time': False,
                'slam_mode': True,
                'base_frame': 'base_footprint',
                'odom_frame': 'odom',
                'map_frame': 'map',
                'scan_topic': '/scan',
                'resolution': 0.05,
                'max_laser_range': 12.0,
                'solver_plugin': 'solver_plugins::CeresSolver',
                'use_scan_matching_odom': True
            }],
            output="screen",
        ),
        # Node(
        #     package="teleop_twist_keyboard",
        #     executable="teleop_twist_keyboard",
        #     name="teleop_twist_keyboard",
        #     output="screen",
        #     prefix="xterm -e"
        # ),
        # Node(
        #     package="nav2_bringup",
        #     executable="bringup_launch.py",
        #     name="nav2_bringup",
        #     output="screen",
        #     parameters=["/ros2_ws/src/jetracer_navigation/config/nav2_params.yaml"]
        # ),
        # Node(
        #     package="laser_geometry",
        #     executable="laser_scan_to_pointcloud",
        #     name="laser_scan_to_pointcloud",
        #     parameters=[{
        #         'target_frame': 'laser_frame',
        #         'timeout': 0.1,
        #         'max_range': 12.0
        #     }],
        #     remappings=[
        #         ('scan', '/scan'),
        #         ('cloud', '/points'),
        #     ],
        #     output="screen"
        # ),
        # Node(
        #     package="pedestrian_fusion",
        #     executable="pedestrian_fusion_node",
        #     name="pedestrian_fusion",
        #     output="screen"
        # ),
    ])