from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def create_node(package, executable, name, parameters=None, output="screen"):
    if parameters and isinstance(parameters, str):
        parameters = [PathJoinSubstitution([FindPackageShare(package), 'config', parameters])]
    elif parameters and isinstance(parameters, dict):
        parameters = [parameters]
    else:
        parameters=[]
    return Node(
        package=package,
        executable=executable,
        name=name,
        parameters=parameters,
        output=output
    )

def generate_launch_description():
    sensor_nodes = [
        ("jetracer_sensors", "imu_sensor_node", "imu_sensor", "imu.yaml"),
        ("jetracer_sensors", "battery_monitor_node", "battery_monitor", "battery.yaml"),
        ("jetracer_sensors", "wheel_encoder_node", "wheel_encoder", "encoders.yaml"),
        ("rplidar_ros", "rplidar_node", "rplidar", {'serial_port': '/dev/ttyACM1', 'frame_id': 'laser'}),
        ("v4l2_camera", "v4l2_camera_node", "usb_camera", {'video_device': '/dev/video0', 'image_size': [640, 480], 'frame_rate': 30.0}),
    ]

    control_nodes = [
        ("jetracer_control", "motor_driver", "motor_driver", "motor_driver.yaml"),
    ]

    nodes = [create_node(pkg, exe, name, params) for pkg, exe, name, params in (sensor_nodes + control_nodes)]

    return LaunchDescription(nodes)