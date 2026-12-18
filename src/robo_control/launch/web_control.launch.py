"""Expose the simulated robot's browser relay on localhost."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    namespace = LaunchConfiguration('robot_namespace').perform(context).strip('/')
    prefix = f'/{namespace}' if namespace else ''
    publish = [prefix + '/web/drive', prefix + '/web/lift']
    subscribe = [prefix + name for name in (
        '/web/ready', '/odom', '/joint_states', '/scan', '/ir_sensor/scan',
    )]
    return [
        Node(package='robo_control', executable='web_control.py', namespace=namespace),
        Node(package='rosbridge_server', executable='rosbridge_websocket',
             parameters=[{
                 'address': '127.0.0.1',
                 'port': ParameterValue(LaunchConfiguration('port'), value_type=int),
                 'topics_pub_glob': ParameterValue(str(publish), value_type=str),
                 'topics_sub_glob': ParameterValue(str(subscribe), value_type=str),
                 'services_glob': ParameterValue('[]', value_type=str),
                 'actions_glob': ParameterValue('[]', value_type=str),
             }], output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('port', default_value='9090'),
        OpaqueFunction(function=setup),
    ])
