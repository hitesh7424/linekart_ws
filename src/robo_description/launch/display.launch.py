from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('robo_description'))
    urdf_path = str(pkg_share / 'urdf' / 'robo.urdf.xacro')
    rviz_path = str(pkg_share / 'rviz' / 'robo.rviz')

    def launch_setup(context):
        actions = []
        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
        tf_prefix = f'{ns}/' if ns else ''
        start_rsp = IfCondition(LaunchConfiguration('start_rsp')).evaluate(context)
        use_rviz = IfCondition(LaunchConfiguration('rviz')).evaluate(context)
        use_jsp_gui = IfCondition(LaunchConfiguration('state_publisher_gui')).evaluate(context)

        if start_rsp:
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

        if use_jsp_gui:
            actions.append(Node(
                package='joint_state_publisher_gui',
                executable='joint_state_publisher_gui',
                namespace=ns,
            ))

        if use_rviz:
            actions.append(Node(
                package='rviz2',
                executable='rviz2',
                namespace=ns,
                arguments=['-d', rviz_path],
                output='screen',
            ))

        return actions

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('state_publisher_gui', default_value='true'),
        DeclareLaunchArgument('start_rsp', default_value='true'),
        DeclareLaunchArgument('robot_namespace', default_value=''),
        OpaqueFunction(function=launch_setup),
    ])
