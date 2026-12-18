import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _namespaced_rviz_config(rviz_path: str, ns: str) -> str:
    if not ns:
        return rviz_path
    text = Path(rviz_path).read_text(encoding='utf-8')
    text = text.replace('Fixed Frame: odom', f'Fixed Frame: {ns}/odom')
    for topic in (
        '/robot_description',
        '/camera/left/image_raw',
        '/camera/depth/image_vis',
        '/odom',
        '/scan',
    ):
        text = text.replace(f'Value: {topic}', f'Value: /{ns}{topic}')
    out_path = Path(tempfile.gettempdir()) / f'robo_{ns}.rviz'
    out_path.write_text(text, encoding='utf-8')
    return str(out_path)


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('robo_diff_description'))
    urdf_path = str(pkg_share / 'urdf' / 'robo.urdf.xacro')
    rviz_path = str(pkg_share / 'rviz' / 'robo.rviz')

    def launch_setup(context):
        actions = []
        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
        tf_prefix = f'{ns}/' if ns else ''
        start_rsp = IfCondition(LaunchConfiguration('start_rsp')).evaluate(context)
        use_rviz = IfCondition(LaunchConfiguration('rviz')).evaluate(context)
        use_jsp_gui = IfCondition(LaunchConfiguration('state_publisher_gui')).evaluate(context)
        use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
        cfg_rviz = LaunchConfiguration('rviz_config').perform(context) or rviz_path

        if start_rsp:
            xacro_cmd = [
                'xacro ', urdf_path,
                ' robot_namespace:=', ns,
                ' robot_type:=', LaunchConfiguration('robot_type').perform(context),
                ' enable_top_plate:=', LaunchConfiguration('enable_top_plate').perform(context),
                ' enable_ir_module:=', LaunchConfiguration('enable_ir_module').perform(context),
                ' enable_lidar:=', LaunchConfiguration('enable_lidar').perform(context),
                ' enable_stereo_camera:=', LaunchConfiguration('enable_stereo_camera').perform(context),
                ' enable_rear_camera:=', LaunchConfiguration('enable_rear_camera').perform(context),
                ' enable_imu:=', LaunchConfiguration('enable_imu').perform(context),
            ]
            robot_description = ParameterValue(
                Command(xacro_cmd),
                value_type=str,
            )
            actions.append(Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                namespace=ns,
                parameters=[{
                    'robot_description': robot_description,
                    'frame_prefix': tf_prefix,
                    'use_sim_time': use_sim_time,
                }],
            ))

        if use_jsp_gui:
            actions.append(Node(
                package='joint_state_publisher_gui',
                executable='joint_state_publisher_gui',
                namespace=ns,
                parameters=[{'use_sim_time': use_sim_time}],
            ))

        if use_rviz:
            actions.append(Node(
                package='rviz2',
                executable='rviz2',
                namespace=ns,
                arguments=['-d', _namespaced_rviz_config(cfg_rviz, ns)],
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
            ))

        return actions

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('state_publisher_gui', default_value='true'),
        DeclareLaunchArgument('start_rsp', default_value='true'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz_config', default_value=''),
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('robot_type', default_value='robo_diff'),
        DeclareLaunchArgument('enable_top_plate', default_value='true'),
        DeclareLaunchArgument('enable_ir_module', default_value='true'),
        DeclareLaunchArgument('enable_lidar', default_value='true'),
        DeclareLaunchArgument('enable_stereo_camera', default_value='true'),
        DeclareLaunchArgument('enable_rear_camera', default_value='true'),
        DeclareLaunchArgument('enable_imu', default_value='true'),
        OpaqueFunction(function=launch_setup),
    ])
