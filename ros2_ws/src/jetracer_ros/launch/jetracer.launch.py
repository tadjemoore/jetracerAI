from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([

        # JetRacer Node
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
            output="screen",
        ),

        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="usb_camera",
            parameters=[{
                'video_device': '/dev/video0',
                'image_size': [640, 480],
                'frame_rate': 30.0,
            }]
        ),

        # EKF Node (robot_localization)
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[{
                'frequency': 30.0,
                'sensor_timeout': 0.5,
                'two_d_mode': True,
                'odom_frame': 'odom_combined',
                'base_link_frame': 'base_footprint',
                'world_frame': 'map',
                'odom0': '/odom_raw',
                'odom0_config': [True, True, False,  # x, y, z
                                 False, False, True,  # roll, pitch, yaw
                                 False, False, False], # linear velocities
                'imu0': '/imu/data_raw',
                'imu0_config': [False, False, False,
                                True, True, True,
                                False, False, False],
                'odom0_queue_size': 10,
                'imu0_queue_size': 10,
                'use_control': False
            }],
            output="screen"
        ),

        # RPLidar Node
        Node(
            package="rplidar_ros",
            executable="rplidar_node",
            name="rplidar",
            parameters=[{
                'serial_port': '/dev/ttyACM1',
                'serial_baudrate': 115200,
                'frame_id': 'laser',
                'inverted': False,
                'angle_compensate': True
            }],
            output="screen"
        ),

        # Static TF: base_footprint -> laser_frame
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_laser",
            arguments=[
                "0", "0", "0.15",  # x,y,z
                "3.14", "0", "0",     # roll,pitch,yaw
                "base_footprint",
                "laser"
            ],
            output="screen"
        ),

        # Static TF: base_footprint -> base_imu_link
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_imu",
            arguments=[
                "0", "0", "0.02",  # x,y,z
                "0", "0", "0",     # roll,pitch,yaw
                "base_footprint",
                "base_imu_link"
            ],
            output="screen"
        ),

        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_link_to_base_footprint",
            arguments=[
                "0", "0", "0",  # x,y,z
                "0", "0", "0",     # roll,pitch,yaw
                "base_link",
                "base_footprint"
            ],
        ),

        # SLAM Toolbox
        Node(
            package="slam_toolbox",
            executable="async_slam_toolbox_node",
            name="slam_toolbox",
            parameters=[{
                'use_sim_time': False,
                'slam_mode': True,
                'base_frame': 'base_footprint',
                'odom_frame': 'odometry/filtered',
                'map_frame': 'map',
                'scan_topic': 'scan',
                'resolution': 0.05,
                'max_laser_range': 12.0,
                'solver_plugin': 'solver_plugins::CeresSolver',
                'use_scan_matching_odom': True,
                'scan_queue_size': 50
            }],
            output="screen"
        ),

    ])
