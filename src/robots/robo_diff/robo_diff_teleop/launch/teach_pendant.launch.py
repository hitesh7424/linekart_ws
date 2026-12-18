from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('robo_diff_teleop'))
    default_cfg = str(pkg_share / 'config' / 'teleop.yaml')

    def launch_setup(context):
        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
        use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
        return [
            Node(
                package='robo_diff_teleop',
                executable='teach_pendant.py',
                namespace=ns,
                parameters=[
                    LaunchConfiguration('teleop_config_file').perform(context),
                    {
                        'robot_namespace': ns,
                        'use_sim_time': use_sim_time,
                    },
                ],
                output='screen',
            )
        ]

    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('teleop_config_file', default_value=default_cfg),
        OpaqueFunction(function=launch_setup),
    ])
