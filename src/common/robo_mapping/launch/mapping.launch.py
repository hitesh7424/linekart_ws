import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.parameter_descriptions import ParameterValue
from lifecycle_msgs.msg import Transition


def _resolve_src_maps_dir(share_maps_dir: Path) -> Path:
    if share_maps_dir.is_dir():
        for item in share_maps_dir.iterdir():
            if item.is_symlink():
                return item.resolve().parent
    return share_maps_dir


def _namespaced_slam_config(cfg_path: str, ns: str) -> str:
    if not ns:
        return cfg_path
    text = Path(cfg_path).read_text(encoding='utf-8')
    text = text.replace('odom_frame: odom', f'odom_frame: {ns}/odom')
    text = text.replace('map_frame: map', f'map_frame: {ns}/map')
    text = text.replace('base_frame: base_footprint', f'base_frame: {ns}/base_footprint')
    out_path = Path(tempfile.gettempdir()) / f'slam_{ns}.yaml'
    out_path.write_text(text, encoding='utf-8')
    return str(out_path)


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('robo_diff_mapping'))
    default_cfg = str(pkg_share / 'config' / 'mapper_params_online_async.yaml')

    def launch_setup(context):
        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
        use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
        cfg = _namespaced_slam_config(LaunchConfiguration('slam_config_file').perform(context), ns)
        share_maps_dir = pkg_share / 'maps'
        src_maps_dir = _resolve_src_maps_dir(share_maps_dir)

        slam_map_arg = LaunchConfiguration('slam_map').perform(context).strip()
        slam_base = ''
        if slam_map_arg:
            p = Path(slam_map_arg)
            slam_base = str(p.with_suffix('')) if p.suffix in ('.yaml', '.pgm', '.posegraph', '.data') else slam_map_arg

        slam_params = {
            'use_lifecycle_manager': False,
            'use_sim_time': use_sim_time,
        }
        actions = []
        if slam_base:
            if Path(f'{slam_base}.posegraph').is_file() and Path(f'{slam_base}.data').is_file():
                slam_params['map_file_name'] = slam_base
                slam_params['map_start_at_dock'] = True
                actions.append(LogInfo(msg=f'[robo_diff_mapping] Loading SLAM pose-graph from "{slam_base}" to continue mapping.'))
            else:
                actions.append(LogInfo(msg=f'[robo_diff_mapping] No pose-graph at "{slam_base}.posegraph/.data" yet; starting fresh SLAM map.'))

        slam_node = LifecycleNode(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            namespace=ns,
            parameters=[cfg, slam_params],
            output='screen',
        )

        configure_event = EmitEvent(
            event=ChangeState(
                lifecycle_node_matcher=matches_action(slam_node),
                transition_id=Transition.TRANSITION_CONFIGURE,
            )
        )

        activate_event = RegisterEventHandler(
            OnStateTransition(
                target_lifecycle_node=slam_node,
                start_state='configuring',
                goal_state='inactive',
                entities=[
                    EmitEvent(
                        event=ChangeState(
                            lifecycle_node_matcher=matches_action(slam_node),
                            transition_id=Transition.TRANSITION_ACTIVATE,
                        )
                    )
                ],
            )
        )

        actions.extend([slam_node, configure_event, activate_event])

        auto_save = LaunchConfiguration('auto_save_map').perform(context).strip().lower() == 'true'
        if auto_save:
            save_base = LaunchConfiguration('save_map_base').perform(context).strip()
            if not save_base:
                if slam_base:
                    sb = Path(slam_base)
                    save_base = str(src_maps_dir / sb.name) if sb.parent.resolve() == share_maps_dir.resolve() else slam_base
                else:
                    save_base = str(src_maps_dir / 'room')
            save_interval = float(LaunchConfiguration('save_interval_sec').perform(context))
            actions.append(Node(
                package='robo_diff_mapping',
                executable='slam_map_sync.py',
                name='slam_map_sync',
                namespace=ns,
                parameters=[{
                    'use_sim_time': use_sim_time,
                    'save_map_base': save_base,
                    'share_maps_dir': str(share_maps_dir),
                    'save_interval_sec': save_interval,
                }],
                output='screen',
            ))

        return actions

    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('slam_config_file', default_value=default_cfg),
        DeclareLaunchArgument('slam_map', default_value='', description='Base path (or .yaml/.posegraph) to load and continue mapping'),
        DeclareLaunchArgument('auto_save_map', default_value='false'),
        DeclareLaunchArgument('save_map_base', default_value=''),
        DeclareLaunchArgument('save_interval_sec', default_value='10.0'),
        OpaqueFunction(function=launch_setup),
    ])
