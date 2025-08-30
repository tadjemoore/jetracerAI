from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    map_file = '/Car/ros2_ws/maps/office_map.yaml'
    nav2_params_file = os.path.join(get_package_share_directory('jetracer_ros'), 'config', 'nav2_params.yaml')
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
                'coefficient_d': 1500.0,
                'kp': 350,
                'ki': 120,
                'kd': 0,
                'servo_bias': 0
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
                'frame_rate': 30.0
            }]
        ),

        # EKF Node (robot_localization) - Fixed configuration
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
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[{
                 'use_sim_time': False,
                'base_frame_id': 'base_footprint',
                'global_frame_id': 'map',
                'odom_frame_id': 'odom',
                'scan_topic': '/scan',
                'transform_tolerance': 1.0,
                'laser_max_range': 6.0,
                'laser_min_range': 0.1,
                'max_particles': 2000,
                'min_particles': 500,
                'update_min_d': 0.25,
                'update_min_a': 0.2,
                'tf_broadcast': True,
                'laser_model_type': 'likelihood_field'
            }]
        ),

        # RPLidar Node - FIXED frame_id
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

        # Static TF: base_footprint -> base_link
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_footprint_to_base_link",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0",
                "--roll", "0", "--pitch", "0", "--yaw", "0",
                "--frame-id", "base_footprint",
                "--child-frame-id", "base_link"
            ],
            output="screen"
        ),

        # Static TF: base_link -> laser_frame
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_laser",
            arguments=[
                "--x", "0", "--y", "0", "--z", "0.15",
                "--roll", "0.0", "--pitch", "0", "--yaw", "0",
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

        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[{
                'yaml_filename': map_file,
                'use_sim_time': False
            }]
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': False,
                'autostart': True,
                'node_names': ['map_server', 'amcl']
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
            }],
            remappings =[
                    ('/nav_cmd_vel', '/cmd_vel'),  # Remap output to cmd_vel
                    ('/safe_cmd_vel', '/cmd_vel_safe')  # Remap safe cmd_vel output
            ],
            output="screen"
        ),

        #----uncomment for mapping-------#
        # # SLAM Toolbox - Fixed configuration
        # Node(
        #     package="slam_toolbox",
        #     executable="sync_slam_toolbox_node",  # Changed to sync for better real-time performance
        #     name="slam_toolbox",
        #     parameters=[{
        #         'use_sim_time': False,
                
        #         # Core SLAM settings
        #         'slam_mode': True,
        #         'base_frame': 'base_footprint',
        #         'odom_frame': 'odom',  # Changed from 'odom_combined'
        #         'map_frame': 'map',
        #         'scan_topic': '/scan',
        #         'mode': 'mapping',
                
        #         # Map settings
        #         'resolution': 0.05,
        #         'max_laser_range': 6.0,
        #         'minimum_travel_distance': 0.01,  # Minimum distance to travel before update
        #         'minimum_travel_heading': 0.01,   # Minimum heading change before update
        #         'scan_buffer_size': 10,
        #         'scan_buffer_maximum_scan_distance': 6.0,
        #         'link_match_minimum_response_fine': 0.15,
        #         'link_scan_maximum_distance': 0.5,
        #         'loop_search_maximum_distance': 2.0,
        #         'do_loop_closing': True,
        #         'loop_match_minimum_chain_size': 10,
        #         'loop_match_maximum_variance_coarse': 2.0,
        #         'loop_match_minimum_response_coarse': 0.4,
        #         'loop_match_minimum_response_fine': 0.5,
        #         'scan_matching_min_response': 0.1,
        #         'correlation_search_space_dimension': 0.3,
        #         'correlation_search_space_resolution': 0.01,
        #         'correlation_search_space_smear_deviation': 0.1,
                
        #         # Solver settings
        #         'solver_plugin': 'solver_plugins::CeresSolver',
        #         'ceres_linear_solver': 'SPARSE_NORMAL_CHOLESKY',
        #         'ceres_preconditioner': 'SCHUR_JACOBI',
        #         'ceres_trust_strategy': 'LEVENBERG_MARQUARDT',
        #         'ceres_dogleg_type': 'TRADITIONAL_DOGLEG',
        #         'ceres_loss_function': 'Huberloss',
                
        #         # Scan matcher settings
        #         'use_scan_matching': True,
        #         'use_scan_barycenter': True,
        #         'minimum_angle_penalty': 0.9,
        #         'minimum_distance_penalty': 0.3,
        #         'use_response_expansion': True,
        #         'transform_publish_period': 0.01,  # 50Hz transform publishing
                
        #         # Performance settings
        #         'max_laser_range': 6.0,
        #         'throttle_scans': 1,
        #         'transform_timeout': 0.05,
        #         'tf_buffer_duration': 10.0,
        #         'stack_size_to_use': 40000000,  # 40MB stack size
        #         'enable_interactive_mode': True
        #     }],
        #     output="screen",
        #     respawn=True
        # ),
        # ADD: Missing camera transform
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_to_camera",
            arguments=[
                "--x", "0.1", "--y", "0", "--z", "0.1",
                "--roll", "0.0", "--pitch", "0", "--yaw", "0",
                "--frame-id", "base_link",
                "--child-frame-id", "camera_link"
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
    ])