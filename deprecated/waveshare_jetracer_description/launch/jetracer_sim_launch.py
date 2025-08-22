# launch/jetracer_sim_launch.py

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
    pkg_share = FindPackageShare('waveshare_jetracer_description').find('waveshare_jetracer_description')
    xacro_file = os.path.join(pkg_share, 'urdf', 'jetracer.xacro')

    # Use xacro to process URDF file
    robot_description = {'robot_description': Command(['xacro ', xacro_file])}

    # Gazebo launch command (can replace world.sdf path here)
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-r', '-v4', '--world', os.path.join(pkg_share, 'worlds', 'jetracer_world.sdf')],
        output='screen'
    )

    # Spawn robot in Gazebo
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-entity', 'jetracer'],
        output='screen'
    )

    # Robot state publisher to publish TF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        spawn_entity,
    ])
