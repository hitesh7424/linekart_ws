import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _namespaced_nav_config(cfg_path: str, ns: str) -> str:
    if not ns:
        return cfg_path
    text = Path(cfg_path).read_text(encoding='utf-8')
    text = text.replace('global_frame_id: "map"', f'global_frame_id: "{ns}/map"')
    text = text.replace('odom_frame_id: "odom"', f'odom_frame_id: "{ns}/odom"')
    text = text.replace('base_frame_id: "base_footprint"', f'base_frame_id: "{ns}/base_footprint"')
    text = text.replace('global_frame: map', f'global_frame: {ns}/map')
    text = text.replace('global_frame: odom', f'global_frame: {ns}/odom')
    text = text.replace('local_frame: odom', f'local_frame: {ns}/odom')
    text = text.replace('robot_base_frame: base_footprint', f'robot_base_frame: {ns}/base_footprint')
    data = yaml.safe_load(text)
    if isinstance(data, dict) and ns not in data:
        data = {ns: data}
    out_path = Path(tempfile.gettempdir()) / f'nav2_{ns}.yaml'
    out_path.write_text(yaml.safe_dump(data, sort_keys=False), encoding='utf-8')
    return str(out_path)


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('diff_robo_navigation'))
    map_share = Path(get_package_share_directory('diff_robo_mapping'))
    default_cfg = str(pkg_share / 'config' / 'nav2_params.yaml')
    default_map = str(map_share / 'maps' / 'room_map.yaml')

    def launch_setup(context):
        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
        use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
        use_slam = LaunchConfiguration('use_slam').perform(context).strip().lower() == 'true'
        map_yaml = LaunchConfiguration('map').perform(context)
        cfg = _namespaced_nav_config(LaunchConfiguration('nav2_config_file').perform(context), ns)

        lifecycle_nodes = []
        nodes = []
        if not use_slam:
            lifecycle_nodes.extend(['map_server', 'amcl'])
            nodes.extend([
                Node(
                    package='nav2_map_server',
                    executable='map_server',
                    name='map_server',
                    namespace=ns,
                    parameters=[cfg, {'use_sim_time': use_sim_time, 'yaml_filename': map_yaml}],
                    output='screen',
                ),
                Node(
                    package='nav2_amcl',
                    executable='amcl',
                    name='amcl',
                    namespace=ns,
                    parameters=[cfg, {'use_sim_time': use_sim_time}],
                    output='screen',
                ),
            ])

        lifecycle_nodes.extend([
            'controller_server',
            'planner_server',
            'behavior_server',
            'bt_navigator',
            'velocity_smoother',
            'collision_monitor',
        ])

        nodes.extend([
            Node(
                package='nav2_controller',
                executable='controller_server',
                name='controller_server',
                namespace=ns,
                parameters=[cfg, {'use_sim_time': use_sim_time}],
                remappings=[('cmd_vel', 'cmd_vel_nav')],
                output='screen',
            ),
            Node(
                package='nav2_planner',
                executable='planner_server',
                name='planner_server',
                namespace=ns,
                parameters=[cfg, {'use_sim_time': use_sim_time}],
                output='screen',
            ),
            Node(
                package='nav2_behaviors',
                executable='behavior_server',
                name='behavior_server',
                namespace=ns,
                parameters=[cfg, {'use_sim_time': use_sim_time}],
                remappings=[('cmd_vel', 'cmd_vel_nav')],
                output='screen',
            ),
            Node(
                package='nav2_bt_navigator',
                executable='bt_navigator',
                name='bt_navigator',
                namespace=ns,
                parameters=[cfg, {'use_sim_time': use_sim_time}],
                output='screen',
            ),
            Node(
                package='nav2_velocity_smoother',
                executable='velocity_smoother',
                name='velocity_smoother',
                namespace=ns,
                parameters=[cfg, {'use_sim_time': use_sim_time}],
                remappings=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel_smoothed')],
                output='screen',
            ),
            Node(
                package='nav2_collision_monitor',
                executable='collision_monitor',
                name='collision_monitor',
                namespace=ns,
                parameters=[cfg, {'use_sim_time': use_sim_time}],
                output='screen',
            ),
            Node(
                package='nav2_lifecycle_manager',
                executable='lifecycle_manager',
                name='lifecycle_manager_navigation',
                namespace=ns,
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'autostart': True,
                    'bond_timeout': 10.0,
                    'node_names': lifecycle_nodes,
                }],
                output='screen',
            ),
            Node(
                package='diff_robo_navigation',
                executable='nav_safety_bridge.py',
                name='nav_safety_bridge',
                namespace=ns,
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
            ),
        ])
        return nodes

    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_slam', default_value='false'),
        DeclareLaunchArgument('map', default_value=default_map),
        DeclareLaunchArgument('nav2_config_file', default_value=default_cfg),
        OpaqueFunction(function=launch_setup),
    ])
