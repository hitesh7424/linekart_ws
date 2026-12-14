import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# (namespace, spawn_x, spawn_y, spawn_yaw) at the 4 off-lane charging docks
FLEET_ROBOTS = [
    ('lk01', -1.0, -1.25, 1.5708),
    ('lk02', 1.0, -1.25, 1.5708),
    ('lk03', -1.0, -3.15, -1.5708),
    ('lk04', 1.0, -3.15, -1.5708),
]


def generate_launch_description():
    pkg_linekart = get_package_share_directory('linekart')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    model_path = os.path.join(pkg_linekart, 'urdf', 'linekart.urdf.xacro')
    default_world_path = os.path.join(pkg_linekart, 'worlds', 'factory_dual_lane.sdf')
    bridge_config_path = os.path.join(pkg_linekart, 'configs', 'gz_bridge.yaml')
    rviz_config_path = os.path.join(pkg_linekart, 'configs', 'linekart.rviz')

    use_rviz = LaunchConfiguration('use_rviz')
    headless = LaunchConfiguration('headless')
    world = LaunchConfiguration('world')

    gz_args_flag = PythonExpression(["'-r -s ' if '", headless, "' == 'true' else '-r '"])

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': [gz_args_flag, world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_nodes = []
    image_topics = []
    for ns, x, y, yaw in FLEET_ROBOTS:
        robot_desc = ParameterValue(
            Command([FindExecutable(name='xacro'), ' ', model_path, f' use_gazebo:=true robot_ns:={ns}']),
            value_type=str,
        )
        robot_nodes.append(
            Node(
                package='tf2_ros',
                executable='static_transform_publisher',
                name=f'{ns}_odom_tf',
                output='screen',
                arguments=[
                    '--x', str(x),
                    '--y', str(y),
                    '--z', '0.0',
                    '--yaw', str(yaw),
                    '--pitch', '0.0',
                    '--roll', '0.0',
                    '--frame-id', 'map',
                    '--child-frame-id', f'{ns}/odom',
                ],
                parameters=[{'use_sim_time': True}],
            )
        )
        robot_nodes.append(
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                name='robot_state_publisher',
                namespace=ns,
                output='screen',
                remappings=[(f'/{ns}/tf', '/tf'), (f'/{ns}/tf_static', '/tf_static')],
                parameters=[{
                    'robot_description': robot_desc,
                    'frame_prefix': f'{ns}/',
                    'use_sim_time': True,
                }],
            )
        )
        robot_nodes.append(
            Node(
                package='ros_gz_sim',
                executable='create',
                output='screen',
                parameters=[{
                    'topic': f'/{ns}/robot_description',
                    'name': ns,
                    'x': x,
                    'y': y,
                    'z': 0.05,
                    'Y': yaw,
                }],
            )
        )
        image_topics.append(f'/{ns}/camera/image_raw')

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        parameters=[{
            'config_file': bridge_config_path,
            'use_sim_time': True,
        }],
    )

    gz_image_bridge = Node(
        package='ros_gz_image',
        executable='image_bridge',
        output='screen',
        arguments=image_topics,
        parameters=[{'use_sim_time': True}],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        arguments=['-d', rviz_config_path],
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Launch RViz2 if true',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo Sim server-only without GUI if true',
        ),
        DeclareLaunchArgument(
            'world',
            default_value=default_world_path,
            description='Absolute path to the Gazebo world SDF file',
        ),
        gz_sim,
        *robot_nodes,
        gz_bridge,
        gz_image_bridge,
        rviz,
    ])
