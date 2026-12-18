from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('robo_bot'))
    gazebo_launch = pkg_share / 'launch' / 'gazebo.launch.py'

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('start_gazebo', default_value='true'),
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('spawn_x', default_value='-2.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.6'),
        DeclareLaunchArgument('spawn_z', default_value='0.012'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gazebo_launch)),
            launch_arguments={
                'world': str(pkg_share / 'worlds' / 'room.sdf'),
                'headless': LaunchConfiguration('headless'),
                'start_gazebo': LaunchConfiguration('start_gazebo'),
                'robot_namespace': LaunchConfiguration('robot_namespace'),
                'spawn_x': LaunchConfiguration('spawn_x'),
                'spawn_y': LaunchConfiguration('spawn_y'),
                'spawn_z': LaunchConfiguration('spawn_z'),
            }.items(),
        ),
    ])
