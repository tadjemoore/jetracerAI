from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    # Include the pedestrian fusion node
    pedestrian_fusion_node = Node(
        package='pedestrian_fusion',
        executable='pedestrian_fusion_node',
        name='pedestrian_fusion_node',
        output='screen',
        remappings=[
            ("/camera/detections", "/peoplenet/detections"),
            ("/lidar/detections", "/rplidar/detections")
        ]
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

    rplidar_node = Node(
        package="rplidar_ros",
        executable="rplidar_node",
        name="rplidar",
        parameters=[{
            'serial_port': '/dev/ttyACM1',
                'frame_id': 'laser'
            }],
            output="screen"
        )

    peoplenet_node = Node(
        package='ros_deep_learning',
        executable='detectnet',
        name='mobilenet',
        output='screen',
        parameters=[{
            "model_path": "/jetson-inference/data/networks/SSD-Mobilenet-v2/ssd_mobilenet_v2_coco.onnx",
            "labels_path": "/jetson-inference/data/networks/SSD-Mobilenet-v2/ssd_mobilenet_v2_coco_labels.txt",
            "input_blob": "input_0",
            "threshold": 0.5,
            "image": "/image_raw",
            "detections": "/detections"
        }]
    )

    leg_detector_node = Node(
        package='leg_detector',
        executable='leg_detector',
        name='leg_detector',
        output='screen',
        parameters=[{
            "scan_topic": "/scan",
            "publish_people": True,
            "fixed_frame": "base_link"
        }]
    )

    return LaunchDescription([
        pedestrian_fusion_node,
        usb_camera_node,
        rplidar_node,
        peoplenet_node,
        leg_detector_node
    ])