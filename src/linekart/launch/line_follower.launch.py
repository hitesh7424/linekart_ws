import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    config_path = os.path.join(
        get_package_share_directory('linekart'),
        'configs',
        'line_follower.yaml',
    )

    return LaunchDescription([
        Node(
            package='linekart',
            executable='line_follower',
            name='line_follower',
            output='screen',
            parameters=[config_path],
        ),
    ])
