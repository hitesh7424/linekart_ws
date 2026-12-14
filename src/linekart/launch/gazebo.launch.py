import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable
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


def _spawn_fleet(context):
    pkg_linekart = get_package_share_directory('linekart')
    model_path = os.path.join(pkg_linekart, 'urdf', 'linekart.urdf.xacro')
    num_bots = max(1, min(len(FLEET_ROBOTS), int(LaunchConfiguration('num_bots').perform(context))))

    nodes = []
    for ns, x, y, yaw in FLEET_ROBOTS[:num_bots]:
        robot_desc = ParameterValue(
            Command([FindExecutable(name='xacro'), ' ', model_path, f' use_gazebo:=true robot_ns:={ns}']),
            value_type=str,
        )
        nodes.append(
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
        nodes.append(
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
    return nodes


def generate_launch_description():
    pkg_linekart = get_package_share_directory('linekart')
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')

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

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        output='screen',
        arguments=['/world/factory_dual_lane/set_pose@ros_gz_interfaces/srv/SetEntityPose'],
        parameters=[{
            'config_file': bridge_config_path,
            'use_sim_time': True,
        }],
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
            'num_bots',
            default_value='1',
            description='Number of robots to spawn (1-4)',
        ),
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
        # NVIDIA PRIME render offload (equivalent to prime-run) + XCB for Wayland stability
        SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
        SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia'),
        SetEnvironmentVariable('__VK_LAYER_NV_optimus', 'NVIDIA_only'),
        SetEnvironmentVariable('QT_QPA_PLATFORM', 'xcb'),
        gz_sim,
        Node(
            package='linekart',
            executable='dashboard_world',
            parameters=[{'world_file': ParameterValue(world, value_type=str)}],
            output='screen',
        ),
        OpaqueFunction(function=_spawn_fleet),
        gz_bridge,
        rviz,
    ])
