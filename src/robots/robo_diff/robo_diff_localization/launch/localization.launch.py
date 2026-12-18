import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue


def _namespaced_ekf_config(cfg_path: str, ns: str) -> str:
    if not ns:
        return cfg_path
    text = Path(cfg_path).read_text(encoding='utf-8')
    text = text.replace('map_frame: map', f'map_frame: {ns}/map')
    text = text.replace('odom_frame: odom', f'odom_frame: {ns}/odom')
    text = text.replace('base_link_frame: base_footprint', f'base_link_frame: {ns}/base_footprint')
    text = text.replace('base_link_frame_output: base_footprint', f'base_link_frame_output: {ns}/base_footprint')
    text = text.replace('world_frame: odom', f'world_frame: {ns}/odom')
    out_path = Path(tempfile.gettempdir()) / f'ekf_{ns}.yaml'
    out_path.write_text(text, encoding='utf-8')
    return str(out_path)


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('robo_diff_localization'))
    default_cfg = str(pkg_share / 'config' / 'ekf.yaml')

    def launch_setup(context):
        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
        use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
        cfg = _namespaced_ekf_config(LaunchConfiguration('ekf_config_file').perform(context), ns)
        return [
            LifecycleNode(
                package='robot_localization',
                executable='ekf_node',
                name='ekf_filter_node',
                namespace=ns,
                parameters=[cfg, {'use_sim_time': use_sim_time}],
                output='screen',
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_localization',
                namespace=ns,
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': True,
                    'bond_timeout': 0.0,
                    'node_names': ['ekf_filter_node'],
                }],
                output='screen',
            ),
        ]

    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('ekf_config_file', default_value=default_cfg),
        OpaqueFunction(function=launch_setup),
    ])
