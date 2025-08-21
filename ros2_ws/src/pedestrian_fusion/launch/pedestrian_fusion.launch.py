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
                'frame_rate': 30.0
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
            'frame_id': 'laser',
            'inverted': False,
            'angle_compensate': True
        }],
        output="screen"
    )

    tf2_laser_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="laser_broadcaster",
        arguments=["0","0","0.15","3.14","0","0","base_link","laser"],
        output="screen"
    )

    # Camera transform - standard ROS camera orientation (X forward, Y left, Z up)
    # Rotate -90 degrees around Z axis, then -90 degrees around Y axis
    # This makes camera X-axis point forward (same as base_link X)
    tf2_camera_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="camera_broadcaster",
        arguments=["0.0","0","0.1","-1.57","0","-1.57","base_link","camera_link"],
        output="screen"
    )

    # peoplenet_node = Node(
    #     package='ros_deep_learning',
    #     executable='tensorrt',
    #     name='yolov8n',
    #     output='screen',
    #     parameters=[{
    #         "model_path": "/jetson-inference/data/networks/yolov8/yolov8n_fp16.engine",
    #         "labels_path": "/jetson-inference/data/networks/yolov8/labels.txt",
    #         "input_blob": "images",
    #         "output_bbox": "output0",
    #         "threshold": 0.5,
    #         "batch_size": 1,
    #         "image": "/camera/image_raw",
    #         "detections": "/detections"
    #     }]
    # )

    return LaunchDescription([
        pedestrian_fusion_node,
        usb_camera_node,
        rplidar_node,
        tf2_laser_node,
        tf2_camera_node,
        # Now using both camera and LiDAR for sensor fusion
    ])