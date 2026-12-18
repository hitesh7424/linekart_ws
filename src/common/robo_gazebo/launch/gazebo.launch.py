import os
from pathlib import Path
import shlex

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg_share = Path(get_package_share_directory('robo_gazebo'))
    desc_share = Path(get_package_share_directory('robo_diff_description'))
    for variable in ('GZ_SIM_RESOURCE_PATH', 'SDF_PATH'):
        paths = os.environ.get(variable, '').split(os.pathsep)
        for entry in (str(pkg_share / 'models'), str(pkg_share.parent), str(desc_share.parent)):
            if entry not in paths:
                paths.insert(0, entry)
        os.environ[variable] = os.pathsep.join(filter(None, paths))

    urdf_path = str(desc_share / 'urdf' / 'robo.urdf.xacro')

    def launch_setup(context):
        actions = []
        start_gz = IfCondition(LaunchConfiguration('start_gazebo')).evaluate(context)
        if start_gz:
            world = LaunchConfiguration('world').perform(context)
            gz_launch = Path(get_package_share_directory('ros_gz_sim')) / 'launch' / 'gz_sim.launch.py'
            headless = IfCondition(LaunchConfiguration('headless')).evaluate(context)
            gui_cfg = str(pkg_share / 'config' / 'gazebo_gui.config')
            gz_args = '-s --headless-rendering ' if headless else f'--gui-config {shlex.quote(gui_cfg)} '
            gz_args += '-r ' + shlex.quote(world)
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(gz_launch)),
                launch_arguments={'gz_args': gz_args}.items(),
            ))

        ns = LaunchConfiguration('robot_namespace').perform(context).strip('/')
        ns_prefix = f'/{ns}' if ns else ''
        tf_prefix = f'{ns}/' if ns else ''
        entity_name = ns or LaunchConfiguration('robot_name').perform(context).strip() or 'robo_diff'

        en_top = IfCondition(LaunchConfiguration('enable_top_plate')).evaluate(context)
        en_ir = IfCondition(LaunchConfiguration('enable_ir_module')).evaluate(context)
        en_lidar = IfCondition(LaunchConfiguration('enable_lidar')).evaluate(context)
        en_cam = IfCondition(LaunchConfiguration('enable_stereo_camera')).evaluate(context)
        en_rear_cam = IfCondition(LaunchConfiguration('enable_rear_camera')).evaluate(context)
        en_imu = IfCondition(LaunchConfiguration('enable_imu')).evaluate(context)

        robot_description = ParameterValue(
            Command([
                'xacro ', urdf_path,
                ' robot_namespace:=', ns,
                ' robot_type:=', LaunchConfiguration('robot_type').perform(context),
                ' enable_top_plate:=', 'true' if en_top else 'false',
                ' enable_ir_module:=', 'true' if en_ir else 'false',
                ' enable_lidar:=', 'true' if en_lidar else 'false',
                ' enable_stereo_camera:=', 'true' if en_cam else 'false',
                ' enable_rear_camera:=', 'true' if en_rear_cam else 'false',
                ' enable_imu:=', 'true' if en_imu else 'false',
            ]),
            value_type=str,
        )

        publish_odom_tf = IfCondition(LaunchConfiguration('publish_odom_tf')).evaluate(context)
        bridge_args = [
            f'{ns_prefix}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            f'{ns_prefix}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            f'{ns_prefix}/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
        ]
        if en_top:
            bridge_args.append(f'{ns_prefix}/top_plate/position@std_msgs/msg/Float64]gz.msgs.Double')
        if en_lidar:
            bridge_args.append(f'{ns_prefix}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan')
        if en_ir:
            bridge_args.extend([
                f'{ns_prefix}/ir_sensor/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                f'{ns_prefix}/ir_sensor/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            ])
        if en_cam:
            bridge_args.extend([
                f'{ns_prefix}/camera/left/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                f'{ns_prefix}/camera/left/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                f'{ns_prefix}/camera/right/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                f'{ns_prefix}/camera/right/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                f'{ns_prefix}/camera/center/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                f'{ns_prefix}/camera/center/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                f'{ns_prefix}/camera/depth/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                f'{ns_prefix}/camera/depth/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            ])
        if en_rear_cam:
            bridge_args.extend([
                f'{ns_prefix}/camera/rear/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                f'{ns_prefix}/camera/rear/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
            ])
        if en_imu:
            bridge_args.extend([
                f'{ns_prefix}/imu/data@sensor_msgs/msg/Imu[gz.msgs.IMU',
                f'{ns_prefix}/imu/mag@sensor_msgs/msg/MagneticField[gz.msgs.Magnetometer',
            ])
        if publish_odom_tf:
            bridge_args.append(f'{ns_prefix}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V')
        bridge_clock = IfCondition(LaunchConfiguration('bridge_clock')).evaluate(context)
        if bridge_clock:
            bridge_args.insert(0, '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock')

        actions.extend([
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                namespace=ns,
                parameters=[{
                    'robot_description': robot_description,
                    'use_sim_time': True,
                    'frame_prefix': tf_prefix,
                }],
            ),
            Node(
                package='ros_gz_sim',
                executable='create',
                namespace=ns,
                arguments=[
                    '-name', entity_name,
                    '-x', LaunchConfiguration('spawn_x'),
                    '-y', LaunchConfiguration('spawn_y'),
                    '-z', LaunchConfiguration('spawn_z'),
                    '-topic', f'{ns_prefix}/robot_description',
                ],
                output='screen',
            ),
            Node(
                package='ros_gz_bridge',
                executable='parameter_bridge',
                namespace=ns,
                arguments=bridge_args,
                output='screen',
            ),
        ])
        return actions

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=str(pkg_share / 'worlds' / 'empty.sdf')),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('start_gazebo', default_value='true'),
        DeclareLaunchArgument('bridge_clock', default_value='true'),
        DeclareLaunchArgument('publish_odom_tf', default_value='true'),
        DeclareLaunchArgument('robot_namespace', default_value=''),
        DeclareLaunchArgument('robot_name', default_value='robo_diff'),
        DeclareLaunchArgument('robot_type', default_value='robo_diff'),
        DeclareLaunchArgument('enable_top_plate', default_value='true'),
        DeclareLaunchArgument('enable_ir_module', default_value='true'),
        DeclareLaunchArgument('enable_lidar', default_value='true'),
        DeclareLaunchArgument('enable_stereo_camera', default_value='true'),
        DeclareLaunchArgument('enable_rear_camera', default_value='true'),
        DeclareLaunchArgument('enable_imu', default_value='true'),
        DeclareLaunchArgument('spawn_x', default_value='0.0'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_z', default_value='0.002'),
        OpaqueFunction(function=launch_setup),
    ])
