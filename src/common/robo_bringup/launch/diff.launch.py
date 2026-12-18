from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    gz_share = Path(get_package_share_directory('robo_gazebo'))
    desc_share = Path(get_package_share_directory('robo_diff_description'))
    ctrl_share = Path(get_package_share_directory('robo_diff_control'))
    loc_share = Path(get_package_share_directory('robo_diff_localization'))
    map_share = Path(get_package_share_directory('robo_mapping'))
    nav_share = Path(get_package_share_directory('robo_diff_navigation'))
    dock_share = Path(get_package_share_directory('robo_diff_docking'))
    perc_share = Path(get_package_share_directory('robo_diff_perception'))
    teleop_share = Path(get_package_share_directory('robo_diff_teleop'))
    web_share = Path(get_package_share_directory('robo_diff_web_bridge'))

    gazebo_launch = str(gz_share / 'launch' / 'gazebo.launch.py')
    display_launch = str(desc_share / 'launch' / 'display.launch.py')
    control_launch = str(ctrl_share / 'launch' / 'control.launch.py')
    localization_launch = str(loc_share / 'launch' / 'localization.launch.py')
    mapping_launch = str(map_share / 'launch' / 'mapping.launch.py')
    navigation_launch = str(nav_share / 'launch' / 'navigation.launch.py')
    docking_launch = str(dock_share / 'launch' / 'docking.launch.py')
    perception_launch = str(perc_share / 'launch' / 'perception.launch.py')
    teleop_launch = str(teleop_share / 'launch' / 'teach_pendant.launch.py')
    web_control_launch = str(web_share / 'launch' / 'web_control.launch.py')

    def launch_setup(context):
        actions = []
        mode = LaunchConfiguration('mode').perform(context).strip().lower()
        sim = IfCondition(LaunchConfiguration('sim')).evaluate(context)
        control = IfCondition(LaunchConfiguration('control')).evaluate(context)
        rviz = IfCondition(LaunchConfiguration('rviz')).evaluate(context)
        teach_pendant = IfCondition(LaunchConfiguration('teach_pendant')).evaluate(context)
        state_pub_gui = IfCondition(LaunchConfiguration('state_publisher_gui')).evaluate(context)
        web_control = IfCondition(LaunchConfiguration('web_control')).evaluate(context)
        stereo_depth = IfCondition(LaunchConfiguration('stereo_depth')).evaluate(context)
        mapping = IfCondition(LaunchConfiguration('mapping')).evaluate(context)
        navigation = IfCondition(LaunchConfiguration('navigation')).evaluate(context)
        docking = IfCondition(LaunchConfiguration('docking')).evaluate(context)
        localization = IfCondition(LaunchConfiguration('localization')).evaluate(context)
        headless = IfCondition(LaunchConfiguration('headless')).evaluate(context)

        if mode:
            valid_modes = {'manual', 'mapping', 'navigation', 'slam_nav', 'visualization', 'hardware'}
            if mode not in valid_modes:
                raise RuntimeError(f'Unknown mode "{mode}". Valid modes: {sorted(valid_modes)}')
            if mode == 'manual':
                sim = True
                control = True
                localization = False
                mapping = False
                navigation = False
                docking = False
            elif mode == 'mapping':
                sim = True
                control = True
                localization = True
                mapping = True
                navigation = False
                docking = False
                if not headless:
                    rviz = True
            elif mode == 'navigation':
                sim = True
                control = True
                localization = True
                mapping = False
                navigation = True
                docking = True
                if not headless:
                    rviz = True
            elif mode == 'slam_nav':
                sim = True
                control = True
                localization = True
                mapping = True
                navigation = True
                docking = True
                if not headless:
                    rviz = True
            elif mode == 'visualization':
                sim = False
                control = False
                localization = False
                mapping = False
                navigation = False
                docking = False
                teach_pendant = False
                rviz = True
                state_pub_gui = True
            elif mode == 'hardware':
                sim = False
                control = True
                mapping = False
                navigation = False
                docking = False

        localization = localization or mapping or navigation
        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
        use_sim_time_arg = LaunchConfiguration('use_sim_time').perform(context).strip().lower()
        use_sim_time = ('true' if sim else 'false') if use_sim_time_arg in ('', 'auto') else use_sim_time_arg

        world_path = LaunchConfiguration('world').perform(context)
        world_stem = Path(world_path).stem
        map_arg = LaunchConfiguration('map').perform(context).strip()
        if map_arg in ('', 'auto'):
            map_file = str(map_share / 'maps' / f'{world_stem}.yaml')
        else:
            map_file = map_arg
        if navigation and not mapping and not Path(map_file).is_file():
            raise RuntimeError(
                f'Navigation requires an existing map YAML file for world "{world_stem}", not found: {map_file}'
            )

        if sim and state_pub_gui:
            actions.append(LogInfo(msg='[robo_bringup] Ignoring state_publisher_gui:=true while sim:=true (Gazebo publishes joint_states).'))
            state_pub_gui = False

        if sim:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gazebo_launch),
                launch_arguments={
                    'world': LaunchConfiguration('world'),
                    'headless': LaunchConfiguration('headless'),
                    'start_gazebo': LaunchConfiguration('start_gazebo'),
                    'bridge_clock': LaunchConfiguration('bridge_clock'),
                    'publish_odom_tf': 'false' if localization else 'true',
                    'robot_namespace': ns,
                    'robot_name': LaunchConfiguration('robot_name'),
                    'robot_type': LaunchConfiguration('robot_type'),
                    'enable_top_plate': LaunchConfiguration('enable_top_plate'),
                    'enable_ir_module': LaunchConfiguration('enable_ir_module'),
                    'enable_lidar': LaunchConfiguration('enable_lidar'),
                    'enable_stereo_camera': LaunchConfiguration('enable_stereo_camera'),
                    'enable_rear_camera': LaunchConfiguration('enable_rear_camera'),
                    'enable_imu': LaunchConfiguration('enable_imu'),
                    'spawn_x': LaunchConfiguration('spawn_x'),
                    'spawn_y': LaunchConfiguration('spawn_y'),
                    'spawn_z': LaunchConfiguration('spawn_z'),
                }.items(),
            ))

            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(perception_launch),
                launch_arguments={
                    'robot_namespace': ns,
                    'use_sim_time': use_sim_time,
                    'stereo_depth': 'true' if stereo_depth else 'false',
                    'depth_vis': 'true',
                }.items(),
            ))

        if sim or control:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(control_launch),
                launch_arguments={
                    'robot_namespace': ns,
                    'use_sim_time': use_sim_time,
                }.items(),
            ))

        if localization:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(localization_launch),
                launch_arguments={
                    'robot_namespace': ns,
                    'use_sim_time': use_sim_time,
                }.items(),
            ))

        if mapping:
            auto_save_arg = LaunchConfiguration('auto_save_map').perform(context).strip().lower()
            auto_save_map = ('true' if mode == 'slam_nav' else 'false') if auto_save_arg in ('', 'auto') else auto_save_arg
            slam_map = str(Path(map_file).with_suffix('')) if mode == 'slam_nav' else ''
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(mapping_launch),
                launch_arguments={
                    'robot_namespace': ns,
                    'use_sim_time': use_sim_time,
                    'slam_map': slam_map,
                    'auto_save_map': auto_save_map,
                }.items(),
            ))

        if navigation:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(navigation_launch),
                launch_arguments={
                    'robot_namespace': ns,
                    'use_sim_time': use_sim_time,
                    'use_slam': 'true' if mapping else 'false',
                    'map': map_file,
                }.items(),
            ))

        if docking:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(docking_launch),
                launch_arguments={
                    'robot_namespace': ns,
                    'use_sim_time': use_sim_time,
                }.items(),
            ))

        if teach_pendant:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(teleop_launch),
                launch_arguments={
                    'robot_namespace': ns,
                    'use_sim_time': use_sim_time,
                }.items(),
            ))

        if rviz or state_pub_gui:
            rviz_cfg = ''
            if navigation:
                rviz_cfg = str(nav_share / 'rviz' / 'navigation.rviz')
            elif mapping:
                rviz_cfg = str(map_share / 'rviz' / 'mapping.rviz')
            elif localization:
                rviz_cfg = str(loc_share / 'rviz' / 'localization.rviz')
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(display_launch),
                launch_arguments={
                    'rviz': 'true' if rviz else 'false',
                    'state_publisher_gui': 'true' if state_pub_gui else 'false',
                    'start_rsp': 'false' if sim else 'true',
                    'use_sim_time': use_sim_time,
                    'rviz_config': rviz_cfg,
                    'robot_namespace': ns,
                    'robot_type': LaunchConfiguration('robot_type'),
                    'enable_top_plate': LaunchConfiguration('enable_top_plate'),
                    'enable_ir_module': LaunchConfiguration('enable_ir_module'),
                    'enable_lidar': LaunchConfiguration('enable_lidar'),
                    'enable_stereo_camera': LaunchConfiguration('enable_stereo_camera'),
                    'enable_rear_camera': LaunchConfiguration('enable_rear_camera'),
                    'enable_imu': LaunchConfiguration('enable_imu'),
                }.items(),
            ))

        if web_control:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(web_control_launch),
                launch_arguments={
                    'robot_namespace': ns,
                    'port': LaunchConfiguration('port'),
                    'use_sim_time': use_sim_time,
                }.items(),
            ))

        return actions

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='', description='Optional preset: manual, mapping, navigation, slam_nav, visualization, hardware'),
        DeclareLaunchArgument('sim', default_value='true'),
        DeclareLaunchArgument('control', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='auto'),
        DeclareLaunchArgument('headless', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('teach_pendant', default_value='true'),
        DeclareLaunchArgument('state_publisher_gui', default_value='false'),
        DeclareLaunchArgument('web_control', default_value='true'),
        DeclareLaunchArgument('port', default_value='9090'),
        DeclareLaunchArgument('stereo_depth', default_value='true'),
        DeclareLaunchArgument('localization', default_value='true'),
        DeclareLaunchArgument('mapping', default_value='true'),
        DeclareLaunchArgument('auto_save_map', default_value='auto', description='Periodically save updated SLAM map (auto enables for mode:=slam_nav)'),
        DeclareLaunchArgument('navigation', default_value='true'),
        DeclareLaunchArgument('docking', default_value='true'),
        DeclareLaunchArgument('map', default_value='auto', description='Map YAML path or "auto" to match world name'),
        DeclareLaunchArgument('world', default_value=str(gz_share / 'worlds' / 'room.sdf')),
        DeclareLaunchArgument('start_gazebo', default_value='true'),
        DeclareLaunchArgument('bridge_clock', default_value='true'),
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('robot_name', default_value='robo_diff'),
        DeclareLaunchArgument('robot_type', default_value='robo_diff'),
        DeclareLaunchArgument('enable_top_plate', default_value='true'),
        DeclareLaunchArgument('enable_ir_module', default_value='false'),
        DeclareLaunchArgument('enable_lidar', default_value='true'),
        DeclareLaunchArgument('enable_stereo_camera', default_value='true'),
        DeclareLaunchArgument('enable_rear_camera', default_value='true'),
        DeclareLaunchArgument('enable_imu', default_value='true'),
        DeclareLaunchArgument('spawn_x', default_value='-1.5'),
        DeclareLaunchArgument('spawn_y', default_value='0.4'),
        DeclareLaunchArgument('spawn_z', default_value='0.012'),
        OpaqueFunction(function=launch_setup),
    ])
