import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


FLEET_ROBOTS = [
    ('lk01', -1.0, -1.25, 1.5708, '/goal_pose', 'charging_1', ['raw_material', 'assembly', 'quality_check']),
    ('lk02', 1.0, -1.25, 1.5708, '/clicked_point', 'charging_2', ['assembly', 'packaging', 'finished_goods']),
    ('lk03', -1.0, -3.15, -1.5708, '/lk03/goal_pose', 'charging_3', ['loading_dock', 'raw_material', 'finished_goods']),
    ('lk04', 1.0, -3.15, -1.5708, '/lk04/goal_pose', 'charging_4', ['quality_check', 'packaging', 'loading_dock']),
]


def _launch_fleet_controllers(context):
    config_path = os.path.join(
        get_package_share_directory('linekart'),
        'configs',
        'line_follower.yaml',
    )
    num_bots = max(1, min(len(FLEET_ROBOTS), int(LaunchConfiguration('num_bots').perform(context))))

    nodes = []
    for ns, x, y, yaw, rviz_goal_topic, home_station, tasks in FLEET_ROBOTS[:num_bots]:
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
                        'manual_max_linear_vel': 5.0,
                        'manual_max_angular_vel': 5.0,
                        'task_stations': tasks,
                        'start_x': x,
                        'start_y': y,
                        'start_yaw': yaw,
                    },
                ],
            )
        )
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'num_bots',
            default_value='1',
            description='Number of line_follower controllers to launch (1-4)',
        ),
        OpaqueFunction(function=_launch_fleet_controllers),
    ])
