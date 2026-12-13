import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = get_package_share_directory('linekart')
    default_model_path = os.path.join(pkg_share, 'urdf', 'linekart.urdf.xacro')

    use_rviz = LaunchConfiguration('use_rviz')
    use_jsp_gui = LaunchConfiguration('use_jsp_gui')
    use_sim_time = LaunchConfiguration('use_sim_time')
    model = LaunchConfiguration('model')

    robot_description = ParameterValue(
        Command([FindExecutable(name='xacro'), ' ', model]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            description='Launch RViz2 if true',
        ),
        DeclareLaunchArgument(
            'use_jsp_gui',
            default_value='true',
            description='Launch joint_state_publisher_gui (if false, runs headless joint_state_publisher)',
        ),
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='false',
            description='Use simulation (Gazebo) clock if true',
        ),
        DeclareLaunchArgument(
            'model',
            default_value=default_model_path,
            description='Absolute path to the robot URDF/xacro file',
        ),

        # Subscribes to /joint_states; publishes /robot_description, /tf, /tf_static
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description,
                'use_sim_time': use_sim_time,
            }],
        ),

        # Subscribes to /robot_description; publishes /joint_states (GUI mode)
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen',
            condition=IfCondition(use_jsp_gui),
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        # Subscribes to /robot_description; publishes /joint_states (headless mode)
        Node(
            package='joint_state_publisher',
            executable='joint_state_publisher',
            name='joint_state_publisher',
            output='screen',
            condition=UnlessCondition(use_jsp_gui),
            parameters=[{'use_sim_time': use_sim_time}],
        ),

        # Subscribes to /robot_description, /tf, /tf_static
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            condition=IfCondition(use_rviz),
            parameters=[{'use_sim_time': use_sim_time}],
        ),
    ])
