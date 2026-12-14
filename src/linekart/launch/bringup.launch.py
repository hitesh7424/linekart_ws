import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_linekart = get_package_share_directory('linekart')
    default_world_path = os.path.join(pkg_linekart, 'worlds', 'factory_dual_lane.sdf')

    num_bots = LaunchConfiguration('num_bots')
    use_rviz = LaunchConfiguration('use_rviz')
    headless = LaunchConfiguration('headless')
    use_rosbridge = LaunchConfiguration('use_rosbridge')
    world = LaunchConfiguration('world')

    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_linekart, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'num_bots': num_bots,
            'use_rviz': use_rviz,
            'headless': headless,
            'world': world,
        }.items(),
    )

    line_follower_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_linekart, 'launch', 'line_follower.launch.py')
        ),
        launch_arguments={
            'num_bots': num_bots,
        }.items(),
    )

    rosbridge_node = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        name='rosbridge_websocket',
        output='screen',
        condition=IfCondition(use_rosbridge),
        parameters=[{
            'port': 9090,
            'use_sim_time': True,
        }],
    )

    distance_mapper_node = Node(
        package='linekart',
        executable='distance_mapper',
        name='distance_mapper',
        output='screen',
        parameters=[{
            'num_bots': num_bots,
            'world': world,
            'use_sim_time': True,
        }],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'num_bots',
            default_value='1',
            description='Number of robots to spawn and control (1-4)',
        ),
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 if true',
        ),
        DeclareLaunchArgument(
            'headless',
            default_value='false',
            description='Run Gazebo Sim headless (server-only) if true',
        ),
        DeclareLaunchArgument(
            'use_rosbridge',
            default_value='true',
            description='Launch rosbridge_websocket for website connection if true',
        ),
        DeclareLaunchArgument(
            'world',
            default_value=default_world_path,
            description='Absolute path to the Gazebo world SDF file',
        ),
        gazebo_launch,
        line_follower_launch,
        distance_mapper_node,
        rosbridge_node,
    ])
