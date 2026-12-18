# Robo Architecture & ROS 2 Interface Inventory

## Repository Structure

```text
robo_ws/
├── src/
│   ├── common/
│   │   ├── robo_bringup/           # Unified top-level launch & integration tests
│   │   └── robo_gazebo/            # Gazebo worlds (empty, room), room_model_v1, ros_gz_bridge, spawner
│   └── robots/
│       ├── robo_diff/
│       │   ├── robo_diff_description/   # URDF/Xacro, STL meshes, materials, RViz configs, display launch
│       │   ├── robo_diff_control/       # Centralized SafetyController (cmd_vel mux, modes, E-stop, lift interlocks)
│       │   ├── robo_diff_perception/    # StereoSGBM depth estimation, ArUco & IR line perception
│       │   ├── robo_diff_teleop/        # Desktop teach pendant GUI (teach_pendant.py)
│       │   ├── robo_diff_web_bridge/    # Localhost rosbridge_server + web_control.py relay
│       │   ├── robo_diff_localization/  # 2D EKF sensor fusion (robot_localization ekf_node)
│       │   ├── robo_diff_mapping/       # SLAM Toolbox online async mapping + saved maps
│       │   ├── robo_diff_navigation/    # Nav2 stack + nav_safety_bridge
│       │   └── robo_diff_docking/       # Autonomous ArUco-guided docking & undocking
│       ├── robo_mecc/                   # Future mecanum-drive robot packages
│       ├── robo_arm/                    # Future robotic arm packages
│       └── robo_drone/                  # Future aerial/drone robot packages
├── website/                # Robot Explorer, MuJoCo browser sim, live ROS 2 dashboard + Nav2 map
├── docs/                   # Architecture & archived LineKart reference
├── README.md
├── CHANGELOG.md
└── commands.md
```

## TF Hierarchy & Ownership

| Parent Frame | Child Frame | Owner Node | Rate / Type |
| --- | --- | --- | --- |
| `map` | `odom` | `slam_toolbox` (mapping) OR `amcl` (navigation) | Dynamic (`/tf`) |
| `odom` | `base_footprint` | `ekf_filter_node` (when `localization:=true`) OR Gazebo `DiffDrive` bridge (when `localization:=false`) | 30 Hz (`/tf`) |
| `base_footprint` | `base_link` -> `chassis_link` -> sensors | `robot_state_publisher` | Static (`/tf_static`) |
| `camera_left_link` | `camera_left_optical_frame` | `robot_state_publisher` | Static (`/tf_static`, `-pi/2, 0, -pi/2`) |
| `camera_right_link` | `camera_right_optical_frame` | `robot_state_publisher` | Static (`/tf_static`, `-pi/2, 0, -pi/2`) |
| `chassis_link` | `left_wheel_link`, `right_wheel_link`, `top_plate_link` | `robot_state_publisher` from `/joint_states` | Dynamic (`/tf`) |

## Topic Inventory (Relative to `robot_namespace`)

| Topic | Type | Publisher(s) | Subscriber(s) |
| --- | --- | --- | --- |
| `/clock` | `rosgraph_msgs/msg/Clock` | `ros_gz_bridge` | All `use_sim_time:=true` nodes |
| `cmd_vel` | `geometry_msgs/msg/Twist` | `safety_controller` (sole publisher) | `ros_gz_bridge` -> Gazebo `DiffDrive` |
| `teleop/cmd_vel` | `geometry_msgs/msg/Twist` | `robo_teach_pendant` | `safety_controller` (priority 100) |
| `web/cmd_vel` | `geometry_msgs/msg/Twist` | `web_control` | `safety_controller` (priority 90) |
| `joy/cmd_vel` | `geometry_msgs/msg/Twist` | Future joystick teleop | `safety_controller` (priority 80) |
| `docking/cmd_vel` | `geometry_msgs/msg/Twist` | Future docking controller | `safety_controller` (priority 60) |
| `nav/cmd_vel` | `geometry_msgs/msg/Twist` | `collision_monitor` | `safety_controller` (priority 50) |
| `web/drive` | `geometry_msgs/msg/Twist` | Browser (`rosbridge_server`) | `web_control` |
| `lift/command` | `std_msgs/msg/Float64` | `robo_teach_pendant`, `web_control` | `safety_controller` |
| `top_plate/position` | `std_msgs/msg/Float64` | `safety_controller` (sole publisher) | `ros_gz_bridge` -> Gazebo `JointPositionController` |
| `web/lift` | `std_msgs/msg/Float64` | Browser (`rosbridge_server`) | `web_control` |
| `control/status` | `std_msgs/msg/String` (JSON) | `safety_controller` | Website (`rosbridge_server`) |
| `control/mode` | `std_msgs/msg/String` | `safety_controller` | `robo_teach_pendant`, `nav_safety_bridge` |
| `control/mode_request` | `std_msgs/msg/String` | `nav_safety_bridge`, Website | `safety_controller` |
| `control/estop` | `std_msgs/msg/Bool` | `robo_teach_pendant`, Website | `safety_controller` |
| `control/estop_active` | `std_msgs/msg/Bool` | `safety_controller` | Monitors |
| `control/ready` | `std_msgs/msg/Bool` | `safety_controller` | `web_control` |
| `web/ready` | `std_msgs/msg/Bool` | `web_control` | Website (`rosbridge_server`) |
| `odom` | `nav_msgs/msg/Odometry` | `ros_gz_bridge` (30 Hz) | `ekf_filter_node`, `safety_controller`, `robo_teach_pendant`, Website |
| `odometry/filtered` | `nav_msgs/msg/Odometry` | `ekf_filter_node` (30 Hz) | Nav2 (`bt_navigator`, `controller_server`, `velocity_smoother`), Website |
| `imu/data` | `sensor_msgs/msg/Imu` | `ros_gz_bridge` (100 Hz) | `ekf_filter_node`, `safety_controller` |
| `imu/mag` | `sensor_msgs/msg/MagneticField` | `ros_gz_bridge` (50 Hz) | Optional |
| `scan` | `sensor_msgs/msg/LaserScan` | `ros_gz_bridge` (7 Hz, 0.10–8.0 m) | `slam_toolbox`, `amcl`, Nav2 costmaps, `collision_monitor`, `safety_controller`, `robo_teach_pendant`, Website |
| `ir_sensor/image_raw` | `sensor_msgs/msg/Image` | `ros_gz_bridge` (64×32 RGB8, 30 Hz) | `robo_teach_pendant`, Website |
| `camera/{left,right}/image_raw` | `sensor_msgs/msg/Image` | `ros_gz_bridge` (1280×800, 30 Hz) | `stereo_depth` |
| `camera/depth/image_raw` | `sensor_msgs/msg/Image` | `stereo_depth` (32FC1) | Optional perception consumers |
| `map` | `nav_msgs/msg/OccupancyGrid` | `slam_toolbox` or `map_server` | Nav2 `global_costmap`, Website |
| `plan`, `local_plan` | `nav_msgs/msg/Path` | `planner_server`, `controller_server` | RViz, Website |

## Services & Actions

- `control/estop_trigger` (`std_srvs/srv/Trigger`): Latches software E-stop.
- `control/estop_reset` (`std_srvs/srv/Trigger`): Resets E-stop when stationary.
- `navigate_to_pose` (`nav2_msgs/action/NavigateToPose`): Nav2 autonomous navigation goal action (exposed via `rosbridge_server` `actions_glob`).
