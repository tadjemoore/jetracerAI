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
                'publish_odom_transform': False,
                'linear_correction': 1.0,
                'coefficient_a': -0.016073,
                'coefficient_b': 0.176183,
                'coefficient_c': -23.428084,
                'coefficient_d': 1500.0
            }],
            output="screen",
            remappings=[("/odom", "/odom_raw")]
        ),

        # robot_localization EKF Node
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[{
                'frequency': 30.0,
                'sensor_timeout': 0.5,
                'two_d_mode': True,
                'odom_frame': 'odom_raw',
                'base_link_frame': 'base_footprint',
                'world_frame': 'odom_combined',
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

        # USB camera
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

        # RPLidar Node
        Node(
            package="rplidar_ros",
            executable="rplidar_node",
            name="rplidar",
            parameters=[{
                'serial_port': '/dev/ttyACM1',
                'serial_baudrate': 115200,
                'frame_id': 'laser_frame',
                'inverted': False,
                'angle_compensate': True
            }],
            output="screen"
        ),

        # Static transform for laser
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_laser",
            arguments=[
                "--x", "0",
                "--y", "0",
                "--z", "0.15",
                "--roll", "3.14",
                "--pitch", "0",
                "--yaw", "0",
                "--frame-id", "base_footprint",
                "--child-frame-id", "laser_frame"
            ],
            output="screen"
        ),

        # Static transform for IMU
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_imu",
            arguments=[
                "--x", "0",
                "--y", "0",
                "--z", "0.02",
                "--roll", "0",
                "--pitch", "0",
                "--yaw", "0",
                "--frame-id", "base_footprint",
                "--child-frame-id", "base_imu_link"
            ],
            output="screen"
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
                'odom_frame': 'odom_combined',
                'map_frame': 'map',
                'scan_topic': '/scan',
                'resolution': 0.05,
                'max_laser_range': 12.0,
                'solver_plugin': 'solver_plugins::CeresSolver',
                'use_scan_matching_odom': True
            }],
            output="screen"
        ),

        # Teleop keyboard (optional)
        # Node(
        #     package="teleop_twist_keyboard",
        #     executable="teleop_twist_keyboard",
        #     name="teleop_twist_keyboard",
        #     output="screen",
        #     prefix="xterm -e"
        # ),

        # Pedestrian fusion (optional)
        # Node(
        #     package="pedestrian_fusion",
        #     executable="pedestrian_fusion_node",
        #     name="pedestrian_fusion",
        #     output="screen"
        # ),

    ])
