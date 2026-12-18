from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup_share = Path(get_package_share_directory('robo_bringup'))
    gz_share = Path(get_package_share_directory('robo_gazebo'))
    robo_diff_launch = str(bringup_share / 'launch' / 'diff.launch.py')

    def launch_setup(context):
        robot_type = LaunchConfiguration('robot_type').perform(context).strip().lower()
        if robot_type != 'robo_diff':
            raise RuntimeError(
                f'Unsupported robot_type "{robot_type}". Currently implemented: robo_diff '
                '(planned: robo_mecc, robo_mani, robo_dron).'
            )
        forwarded = {
            arg: LaunchConfiguration(arg)
            for arg in (
                'mode', 'sim', 'control', 'use_sim_time', 'headless', 'rviz',
                'teach_pendant', 'state_publisher_gui', 'web_control', 'port',
                'stereo_depth', 'localization', 'mapping', 'auto_save_map',
                'navigation', 'docking', 'map', 'world', 'start_gazebo',
                'bridge_clock', 'robot_namespace', 'robot_name', 'robot_type',
                'enable_top_plate', 'enable_ir_module', 'enable_lidar',
                'enable_stereo_camera', 'enable_rear_camera', 'enable_imu', 'spawn_x', 'spawn_y', 'spawn_z',
            )
        }
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(robo_diff_launch),
            launch_arguments=forwarded.items(),
        )]

    return LaunchDescription([
        DeclareLaunchArgument('robot_type', default_value='robo_diff', description='Robot platform to launch (robo_diff)'),
        DeclareLaunchArgument('mode', default_value='', description='Optional preset: manual, mapping, navigation, slam_nav, visualization, hardware'),
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('control', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='auto'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('teach_pendant', default_value='false'),
        DeclareLaunchArgument('state_publisher_gui', default_value='false'),
        DeclareLaunchArgument('web_control', default_value='false'),
        DeclareLaunchArgument('port', default_value='9090'),
        DeclareLaunchArgument('stereo_depth', default_value='false'),
        DeclareLaunchArgument('localization', default_value='false'),
        DeclareLaunchArgument('mapping', default_value='false'),
        DeclareLaunchArgument('auto_save_map', default_value='auto', description='Periodically save updated SLAM map (auto enables for mode:=slam_nav)'),
        DeclareLaunchArgument('navigation', default_value='false'),
        DeclareLaunchArgument('docking', default_value='false'),
        DeclareLaunchArgument('map', default_value='auto', description='Map YAML path or "auto" to match world name'),
        DeclareLaunchArgument('world', default_value=str(gz_share / 'worlds' / 'room.sdf')),
        DeclareLaunchArgument('start_gazebo', default_value='true'),
        DeclareLaunchArgument('bridge_clock', default_value='true'),
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('robot_name', default_value='robo_diff'),
        DeclareLaunchArgument('enable_top_plate', default_value='true'),
        DeclareLaunchArgument('enable_ir_module', default_value='true'),
        DeclareLaunchArgument('enable_lidar', default_value='true'),
        DeclareLaunchArgument('enable_stereo_camera', default_value='true'),
        DeclareLaunchArgument('enable_rear_camera', default_value='true'),
        DeclareLaunchArgument('enable_imu', default_value='true'),
        DeclareLaunchArgument('spawn_x', default_value='-1.5'),
        DeclareLaunchArgument('spawn_y', default_value='0.4'),
        DeclareLaunchArgument('spawn_z', default_value='0.012'),
        OpaqueFunction(function=launch_setup),
    ])
