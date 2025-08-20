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

    # Removed rplidar_node - no longer needed for vision-only detection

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
        usb_camera_node
        # Removed rplidar_node and peoplenet_node - doing detection internally
    ])