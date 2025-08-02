from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare

TODO = "code quality  \
        resolve so its easier to add new nodes"

def create_node(package, executable, name, parameters=None, output="screen"):
    if parameters and isinstance(parameters, str):
        parameters = [PathJoinSubstitution([FindPackageShare(package),'config', parameters])]
    elif parameters and isinstance(parameters, dict):
        parameters = [parameters]
    else:
        parameters =[]
    return Node(
        package=package,
        executable=executable,
        name=name,
        parameters=parameters,
        output=output
    )

def generate_launch_description():

    sensor_nodes_config = [
        ("jetracer_sensors", "imu_sensor_node", "imu_sensor", "imu.yaml"),
        ("jetracer_sensors", "battery_monitor_node", "battery_monitor", "battery.yaml"),
        ("jetracer_sensors", "wheel_encoder_node", "wheel_encoder", "encoders.yaml"),
        ("jetracer_sensors", "oled_display_node", "oled_display", None),
        ("rplidar_ros", "rplidar_node", "rplidar", [{'serial_port': '/dev/ttyACM1', 'frame_id': 'laser'}]),
        ("csi_camera", "csi_camera_node", "camera", [{'image_size': [640, 480], 'frame_rate': 30}]),
        ("jetracer_control", "ackermann_driver", "ackermann_driver",[{"i2c_bus":1}, {"i2c_address": 0x10}]),
        ("jetracer_control", "rp2040_interface_node", "rp2040_interface", "rp2040.yaml")
    ]
    nodes =[
       create_node(package, executable, name, parameters)
       for package, executable, name, parameters in sensor_nodes_config
    ]
    return LaunchDescription(nodes)