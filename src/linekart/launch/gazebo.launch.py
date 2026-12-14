import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_linekart = get_package_share_directory('linekart')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

    model_path = os.path.join(pkg_linekart, 'urdf', 'linekart.urdf.xacro')
    default_world_path = os.path.join(pkg_linekart, 'worlds', 'factory_warehouse.sdf')
    bridge_config_path = os.path.join(pkg_linekart, 'configs', 'gz_bridge.yaml')
    ekf_config_path = os.path.join(pkg_linekart, 'configs', 'ekf.yaml')

    use_rviz = LaunchConfiguration('use_rviz')
    world = LaunchConfiguration('world')

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', model_path, ' use_gazebo:=true']),
        value_type=str,
    )

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            'gz_args': ['-r ', world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        parameters=[{
            'topic': 'robot_description',
            'name': 'linekart',
            'z': 0.05,
        }],
    )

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
        arguments=['/camera/image_raw'],
        parameters=[{'use_sim_time': True}],
    )

    ekf_node = LifecycleNode(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        namespace='',
        output='screen',
        autostart=True,
        parameters=[ekf_config_path],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        condition=IfCondition(use_rviz),
        parameters=[{'use_sim_time': True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Launch RViz2 if true',
        ),
        DeclareLaunchArgument(
            'world',
            default_value=default_world_path,
            description='Absolute path to the Gazebo world SDF file',
        ),
        gz_sim,
        robot_state_publisher,
        spawn_robot,
        gz_bridge,
        gz_image_bridge,
        ekf_node,
        rviz,
    ])
