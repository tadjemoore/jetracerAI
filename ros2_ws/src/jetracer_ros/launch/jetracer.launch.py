from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='jetracer_ros',
            executable='jetracer_node',
            name='jetracer',
            output='screen',
            parameters=[
                {"port_name": "/dev/ttyACM0"},
                {"publish_odom_transform": True},
                {"linear_correction": 1.0},
                {"coefficient_a": -0.016073},
                {"coefficient_b": 0.176183},
                {"coefficient_c": -23.428084},
                {"coefficient_d": 1500.0},
            ]
        )
    ])