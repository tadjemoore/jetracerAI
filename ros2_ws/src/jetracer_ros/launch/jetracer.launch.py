from launch import LaunchDescription
from launch_ros.actions import Node
from launch_ros import FindPackageShare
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
    launch_nodes = [
        ("jetracer_ros", "jetracer_node", "jetracer", {'port_name': '/dev/ttyACM0', 'publish_odom_transform': True, 'linear_correction': 1.0, 'coefficient_a': -0.016073, 'coefficient_b': 0.176183, 'coefficient_c': -23.428084, 'coefficient_d': 1500.0 }),
        ("v4l2_camera", "v4l2_camera_node", "usb_camera", {'video_device': '/dev/video0', 'image_size': [640, 480], 'frame_rate': 30.0}),    
        ("rplidar_ros", "rplidar_node", "rplidar", {'serial_port': '/dev/ttyACM1', 'frame_id': 'laser'})
        ]
    
    nodes = [create_node(pkg,exe,name,params) for pkg,exe,name,params in (launch_nodes)]
    
    return LaunchDescription(nodes)