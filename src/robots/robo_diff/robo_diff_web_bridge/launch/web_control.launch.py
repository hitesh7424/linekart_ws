"""Expose the simulated robot's browser relay on localhost with restricted permissions."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    namespace = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    prefix = f'/{namespace}' if namespace else ''
    publish = [prefix + name for name in (
        '/web/drive',
        '/web/lift',
        '/control/estop',
        '/control/mode_request',
    )]
    subscribe = [prefix + name for name in (
        '/web/ready',
        '/control/status',
        '/odom',
        '/odometry/filtered',
        '/joint_states',
        '/scan',
        '/ir_sensor/image_raw',
        '/map',
        '/plan',
        '/local_plan',
        '/navigate_to_pose/_action/status',
        '/navigate_to_pose/_action/feedback',
        '/docking/status',
        '/perception/aruco/status',
        '/camera/center/image_raw',
        '/camera/left/image_raw',
        '/camera/right/image_raw',
        '/camera/depth/image_raw',
        '/camera/rear/image_raw',
        '/perception/aruco/debug_image',
        '/imu/data',
        '/tf',
        '/tf_static',
    )]
    if prefix:
        subscribe.extend(['/tf', '/tf_static'])
    services = [prefix + name for name in (
        '/control/estop_trigger',
        '/control/estop_reset',
        '/control/fault_reset',
    )]
    actions = [prefix + '/navigate_to_pose', prefix + '/dock_robot', prefix + '/undock_robot']
    return [
        Node(
            package='robo_diff_web_bridge',
            executable='web_control.py',
            namespace=namespace,
            parameters=[{'use_sim_time': use_sim_time}],
        ),
        Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            parameters=[{
                'address': '127.0.0.1',
                'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                'use_sim_time': use_sim_time,
                'topics_pub_glob': ParameterValue(str(publish), value_type=str),
                'topics_sub_glob': ParameterValue(str(subscribe), value_type=str),
                'services_glob': ParameterValue(str(services), value_type=str),
                'actions_glob': ParameterValue(str(actions), value_type=str),
            }],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('port', default_value='9090'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        OpaqueFunction(function=setup),
    ])
