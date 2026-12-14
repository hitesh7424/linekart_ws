import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


FLEET_ROBOTS = [
    ('lk01', -1.0, -1.25, 1.5708, '/goal_pose', 'charging_1'),
    ('lk02', 1.0, -1.25, 1.5708, '/clicked_point', 'charging_2'),
    ('lk03', -1.0, -3.15, -1.5708, '/lk03/goal_pose', 'charging_3'),
    ('lk04', 1.0, -3.15, -1.5708, '/lk04/goal_pose', 'charging_4'),
]


def generate_launch_description():
    config_path = os.path.join(
        get_package_share_directory('linekart'),
        'configs',
        'line_follower.yaml',
    )

    nodes = []
    for ns, x, y, yaw, rviz_goal_topic, home_station in FLEET_ROBOTS:
        nodes.append(
            Node(
                package='linekart',
                executable='line_follower',
                name='line_follower',
                namespace=ns,
                output='screen',
                parameters=[
                    config_path,
                    {
                        'odom_topic': 'odom',
                        'rviz_goal_topic': rviz_goal_topic,
                        'home_station': home_station,
                        'start_x': x,
                        'start_y': y,
                        'start_yaw': yaw,
                    },
                ],
            )
        )

    return LaunchDescription(nodes)
