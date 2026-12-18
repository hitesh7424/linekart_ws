from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('robo_diff_control'))
    default_cfg = str(pkg_share / 'config' / 'control.yaml')

    def launch_setup(context):
        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
        use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
        cfg = LaunchConfiguration('control_config_file').perform(context)
        cmd_topic = f'/{ns}/cmd_vel' if ns else '/cmd_vel'
        safety_node = Node(
            package='robo_diff_control',
            executable='safety_controller.py',
            namespace=ns,
            parameters=[cfg, {'use_sim_time': use_sim_time}],
            output='screen',
        )
        # Downstream safety fallback: if safety_controller exits abruptly (e.g. SIGKILL),
        # publish an immediate zero Twist so downstream DiffDrive stops.
        stop_on_exit = RegisterEventHandler(
            OnProcessExit(
                target_action=safety_node,
                on_exit=[
                    ExecuteProcess(
                        cmd=['ros2', 'topic', 'pub', '--once', cmd_topic, 'geometry_msgs/msg/Twist', '{}'],
                        output='screen',
                    )
                ],
            )
        )
        return [safety_node, stop_on_exit]

    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('control_config_file', default_value=default_cfg),
        OpaqueFunction(function=launch_setup),
    ])
