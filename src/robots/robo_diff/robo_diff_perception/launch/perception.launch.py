from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('robo_diff_perception'))
    default_cfg = str(pkg_share / 'config' / 'stereo_depth.yaml')

    def launch_setup(context):
        actions = []
        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
        use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
        use_stereo = IfCondition(LaunchConfiguration('stereo_depth')).evaluate(context)
        use_vis = IfCondition(LaunchConfiguration('depth_vis')).evaluate(context)
        use_aruco = IfCondition(LaunchConfiguration('aruco_detector')).evaluate(context)
        use_line = IfCondition(LaunchConfiguration('line_detector')).evaluate(context)
        aruco_cfg = str(pkg_share / 'config' / 'aruco_detector.yaml')
        line_cfg = str(pkg_share / 'config' / 'line_detector.yaml')

        if use_stereo:
            actions.append(Node(
                package='robo_diff_perception',
                executable='stereo_depth.py',
                namespace=ns,
                parameters=[
                    LaunchConfiguration('perception_config_file').perform(context),
                    {
                        'robot_namespace': ns,
                        'use_sim_time': use_sim_time,
                    },
                ],
                output='screen',
            ))
        elif use_vis:
            actions.append(Node(
                package='robo_diff_perception',
                executable='depth_visualizer.py',
                namespace=ns,
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
            ))

        if use_aruco:
            actions.append(Node(
                package='robo_diff_perception',
                executable='aruco_detector.py',
                namespace=ns,
                parameters=[
                    aruco_cfg,
                    {
                        'robot_namespace': ns,
                        'use_sim_time': use_sim_time,
                    },
                ],
                output='screen',
            ))

        if use_line:
            actions.append(Node(
                package='robo_diff_perception',
                executable='line_detector.py',
                namespace=ns,
                parameters=[line_cfg, {'use_sim_time': use_sim_time}],
                output='screen',
            ))

        return actions

    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('stereo_depth', default_value='false'),
        DeclareLaunchArgument('depth_vis', default_value='true'),
        DeclareLaunchArgument('aruco_detector', default_value='true'),
        DeclareLaunchArgument('line_detector', default_value='false'),
        DeclareLaunchArgument('perception_config_file', default_value=default_cfg),
        OpaqueFunction(function=launch_setup),
    ])
