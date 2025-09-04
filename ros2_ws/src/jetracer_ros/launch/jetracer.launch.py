from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os
#Test comment

def generate_launch_description():
    map_file = '/Car/ros2_ws/maps/office_map.yaml'
    nav2_params_file = '/Car/ros2_ws/src/jetracer_ros/config/nav2_params.yaml'
    return LaunchDescription([
        
        # Static TF: base_link -> laser_frame
        Node(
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
        ),

        # Static TF: base_link -> base_imu_link
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_imu",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0.02",
                "--roll", "0", "--pitch", "0", "--yaw", "0",
                "--frame-id", "base_link",
                "--child-frame-id", "base_imu_link"
            ],
            output="screen"
        ),
        # Static TF: base_footprint -> base_link
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_footprint_to_base_link",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0",
                "--roll", "0", "--pitch", "0", "--yaw", "0.0",
                "--frame-id", "base_footprint",
                "--child-frame-id", "base_link"
            ],
            output="screen"
        ),

        Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_broadcaster",
        arguments=["0","0","0","0","0","0.0","map","base_footprint"],
        output="screen"
        ),
        
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_camera",
            arguments=[
                "--x", "0.1", "--y", "0", "--z", "0.05",
                "--roll", "0.0", "--pitch", "0", "--yaw", "0.0",
                "--frame-id", "base_link",
                "--child-frame-id", "camera_link"
            ],
            output="screen"
        ),

        # Hardware nodes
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
                'coefficient_d': 1500.0,
                'kp': 350,
                'ki': 120,
                'kd': 0,
                'servo_bias': 0,
                'connection_timeout': 5.0
            }],
            output="screen",
            respawn= True,
            respawn_delay= 2.0,
        ),

        Node(
            package="v4l2_camera",
            executable="v4l2_camera_node",
            name="usb_camera",
            parameters=[{
                'video_device': '/dev/video0',
                'image_size': [640, 480],
                'frame_rate': 30.0,
                'camera_frame_id': 'camera_link',
            }]
        ),

        # RPLidar Node
        Node(
            package="rplidar_ros",
            executable="rplidar_node",
            name="rplidar",
            parameters=[{
                'serial_port': '/dev/ttyACM1',
                'serial_baudrate': 115200,
                'frame_id': 'laser_frame',  # Changed from 'laser' to 'laser_frame'
                'inverted': False,
                'angle_compensate': True
            }],
            output="screen"
        ),

        # EKF and navigation nodes
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[{
                'frequency': 100.0,
                'sensor_timeout': 0.1,
                'two_d_mode': True,
                'odom_frame': 'odom',
                'base_link_frame': 'base_footprint',
                'world_frame': 'odom',
                'publish_tf': True,
                'odom0': '/odom_raw',
                'odom0_config': [True, True, False,    # x, y, z
                                False, False, True,    # roll, pitch, yaw
                                True, True, False,   # vx, vy, vz - DISABLE velocities to fix spinning
                                False, False, True,   # vroll, vpitch, vyaw  
                                False, False, False],  # ax, ay, az
                  'imu0': '/imu/data_raw',
                  'imu0_config': [False, False, False,   # x, y, z
                                 False, False, False,     # roll, pitch, yaw - ONLY use yaw from IMU
                                 False, False, False,    # vx, vy, vz
                                 False, False, True,     # vroll, vpitch, vyaw - ONLY angular vel Z
                                 False, False, False],   # ax, ay, az - DISABLE IMU accel
                'odom0_queue_size': 10,
                'imu0_queue_size': 10,
                'odom0_differential': False,
                'imu0_differential': True,
                'print_diagnostics': True
            }],
            output="screen"
        ),

        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'yaml_filename': map_file,
                'use_sim_time': False,
                'frame_id': 'map'
            }]
        ),

        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[nav2_params_file]
        ),

        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[nav2_params_file]
        ),

        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[nav2_params_file]
        ),

        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[nav2_params_file]
        ),

        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[nav2_params_file]
        ),

        Node(
            package='nav2_waypoint_follower',
            executable='waypoint_follower',
            name='waypoint_follower',
            output='screen',
            parameters=[nav2_params_file]
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': [
                    'map_server',
                    'amcl',
                    'planner_server',
                    'controller_server',
                    'behavior_server',
                    'bt_navigator',
                    'waypoint_follower'
                ]
            }]
        ),

        Node(
            package="pedestrian_fusion",
            executable="pedestrian_fusion_node",
            name="pedestrian_fusion",
            parameters=[{
                'avoidance_enabled': True,
                'vehicle_max_speed': 2.0,
                'avoidance_update_rate': 20.0,
                'safe_distance': 2.0,
                'emergency_distance': 0.8,
                'max_deceleration': 3.0,
                'lateral_avoidance_gain': 1.5,
                'confidence_threshold': 0.5,
                'nms_threshold': 0.4,
                'incremental_goals_enabled': True,
                'incremental_goal_distance': 3.0,
                'scan_angle_range': 90.0,  # 90 degrees
                'goal_publish_interval': 8.0 #seconds
            }],
            remappings =[
                    ('/goal_pose', '/waypoint'),
                    ('/nav_cmd_vel', '/nav2_cmd_vel'),  # Remap nav2 cmd_vel output
                    ('/cmd_vel', '/cmd_vel'),  # Remap output to cmd_vel
                    ('/safe_cmd_vel', '/cmd_vel'),  # Remap safe cmd_vel output
                    ('/scan', '/scan')
            ],
            output="screen",
        ),
    ])