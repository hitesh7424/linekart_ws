from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    gz_share = Path(get_package_share_directory('robo_gazebo'))
    desc_share = Path(get_package_share_directory('robo_description'))
    ctrl_share = Path(get_package_share_directory('robo_control'))

    gazebo_launch = str(gz_share / 'launch' / 'gazebo.launch.py')
    display_launch = str(desc_share / 'launch' / 'display.launch.py')
    web_control_launch = str(ctrl_share / 'launch' / 'web_control.launch.py')

    def launch_setup(context):
        actions = []
        sim = IfCondition(LaunchConfiguration('sim')).evaluate(context)
        rviz = IfCondition(LaunchConfiguration('rviz')).evaluate(context)
        teach_pendant = IfCondition(LaunchConfiguration('teach_pendant')).evaluate(context)
        state_pub_gui = IfCondition(LaunchConfiguration('state_publisher_gui')).evaluate(context)
        web_control = IfCondition(LaunchConfiguration('web_control')).evaluate(context)
        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')

        if sim:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gazebo_launch),
                launch_arguments={
                    'world': LaunchConfiguration('world'),
                    'headless': LaunchConfiguration('headless'),
                    'start_gazebo': LaunchConfiguration('start_gazebo'),
                    'stereo_depth': LaunchConfiguration('stereo_depth'),
                    'teach_pendant': LaunchConfiguration('teach_pendant'),
                    'robot_namespace': ns,
                    'spawn_x': LaunchConfiguration('spawn_x'),
                    'spawn_y': LaunchConfiguration('spawn_y'),
                    'spawn_z': LaunchConfiguration('spawn_z'),
                }.items(),
            ))
        elif teach_pendant:
            actions.append(Node(
                package='robo_control',
                executable='teach_pendant.py',
                namespace=ns,
                parameters=[{'robot_namespace': ns}],
                output='screen',
            ))

        if rviz or state_pub_gui:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(display_launch),
                launch_arguments={
                    'rviz': LaunchConfiguration('rviz'),
                    'state_publisher_gui': LaunchConfiguration('state_publisher_gui'),
                    'start_rsp': 'false' if sim else 'true',
                    'robot_namespace': ns,
                }.items(),
            ))

        if web_control:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(web_control_launch),
                launch_arguments={
                    'robot_namespace': ns,
                    'port': LaunchConfiguration('port'),
                }.items(),
            ))

        return actions

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('teach_pendant', default_value='false'),
        DeclareLaunchArgument('state_publisher_gui', default_value='false'),
        DeclareLaunchArgument('web_control', default_value='false'),
        DeclareLaunchArgument('port', default_value='9090'),
        DeclareLaunchArgument('stereo_depth', default_value='true'),
        DeclareLaunchArgument('world', default_value=str(gz_share / 'worlds' / 'room.sdf')),
        DeclareLaunchArgument('start_gazebo', default_value='true'),
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('spawn_x', default_value='-1.5'),
        DeclareLaunchArgument('spawn_y', default_value='0.4'),
        DeclareLaunchArgument('spawn_z', default_value='0.012'),
        OpaqueFunction(function=launch_setup),
    ])
