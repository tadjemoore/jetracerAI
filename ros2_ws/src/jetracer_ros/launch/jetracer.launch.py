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
        # Node(
        #     package="nav2_bringup",
        #     executable="bringup_launch.py",
        #     name="nav2_bringup",
        #     output="screen",
        #     parameters=["/ros2_ws/src/jetracer_navigation/config/nav2_params.yaml"]
        # ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="laser_broadcaster",
            arguments=["0","0","0.15","0","0","0","base_link","laser"],
            output="screen"
        ),
        # Node(
        #     package="slam_toolbox",
        #     executable="sync_slam_toolbox_node",
        #     name="slam_toolbox",
        #     parameters=[{
        #         'use_sim_time': False,
        #         'slam_mode': True,
        #         'base_frame': 'base_link',
        #         'odom_frame': 'odom',
        #         'map_frame': 'map',
        #         'scan_topic': 'scan',
        #         'resolution': 0.05,
        #         'max_laser_range': 12.0,
        #         'loop_search_space_resolution': 0.5,
        #         'loop_search_space_smear_deviation': 1.0,
        #         'distance_variance_penalty': 0.1,
        #         'angle_variance_penalty': 0.1,
        #         'use_response_expansion': True,
        #         'min_pass_through': 5,
        #         'occupancy_threshold': 0.65,
        #         'solver_plugin': 'solver_plugins::CeresSolver',
        #         'ceres_linear_solver': 'SPARSE_NORMAL_CHOLESKY',
        #         'ceres_loss_function': 'None'
        #     }],
        #     output="screen",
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
        Node(
            package="pedestrian_fusion",
            executable="pedestrian_fusion_node",
            name="pedestrian_fusion",
            output="screen"
        ),
    ])