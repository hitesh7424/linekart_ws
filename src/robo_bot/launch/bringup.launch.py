from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('robo_bot'))
    gazebo_launch = str(pkg_share / 'launch' / 'gazebo.launch.py')
    urdf_path = str(pkg_share / 'urdf' / 'robo.urdf.xacro')
    rviz_path = str(pkg_share / 'rviz' / 'robo.rviz')

    def launch_setup(context):
        actions = []
        sim = IfCondition(LaunchConfiguration('sim')).evaluate(context)
        rviz = IfCondition(LaunchConfiguration('rviz')).evaluate(context)
        teach_pendant = IfCondition(LaunchConfiguration('teach_pendant')).evaluate(context)
        state_pub_gui = IfCondition(LaunchConfiguration('state_publisher_gui')).evaluate(context)

        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
        tf_prefix = f'{ns}/' if ns else ''

        if sim:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gazebo_launch),
                launch_arguments={
                    'world': LaunchConfiguration('world'),
                    'headless': LaunchConfiguration('headless'),
                    'start_gazebo': LaunchConfiguration('start_gazebo'),
                    'robot_namespace': ns,
                    'spawn_x': LaunchConfiguration('spawn_x'),
                    'spawn_y': LaunchConfiguration('spawn_y'),
                    'spawn_z': LaunchConfiguration('spawn_z'),
                }.items(),
            ))
        elif rviz or state_pub_gui:
            robot_description = ParameterValue(
                Command(['xacro ', urdf_path, ' robot_namespace:=', ns]),
                value_type=str,
            )
            actions.append(Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                namespace=ns,
                parameters=[{
                    'robot_description': robot_description,
                    'frame_prefix': tf_prefix,
                }],
            ))

        if state_pub_gui:
            actions.append(Node(
                package='joint_state_publisher_gui',
                executable='joint_state_publisher_gui',
                namespace=ns,
            ))

        if rviz:
            actions.append(Node(
                package='rviz2',
                executable='rviz2',
                namespace=ns,
                arguments=['-d', rviz_path],
                output='screen',
            ))

        if teach_pendant:
            actions.append(Node(
                package='robo_bot',
                executable='teach_pendant.py',
                namespace=ns,
                parameters=[{'robot_namespace': ns}],
                output='screen',
            ))

        return actions

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('teach_pendant', default_value='false'),
        DeclareLaunchArgument('state_publisher_gui', default_value='false'),
        DeclareLaunchArgument('world', default_value=str(pkg_share / 'worlds' / 'room.sdf')),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('start_gazebo', default_value='true'),
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('spawn_x', default_value='-1.5'),
        DeclareLaunchArgument('spawn_y', default_value='0.4'),
        DeclareLaunchArgument('spawn_z', default_value='0.012'),
        OpaqueFunction(function=launch_setup),
    ])
