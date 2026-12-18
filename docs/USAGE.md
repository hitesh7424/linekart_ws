# Usage & Operation Guide

All primary simulation, visualization, mapping, navigation, and hardware workflows are launched through `robo_bringup/launch/diff.launch.py` (or the top-level dispatcher `robo_bringup/launch/bringup.launch.py`, which defaults to `robot_type:=robo_diff`).

Always source the workspace before launching:

```bash
cd ~/robo_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
```

## Operating Modes (`mode:=...`)

| Mode | Command | Starts |
| :--- | :--- | :--- |
| `manual` | `ros2 launch robo_bringup bringup.launch.py mode:=manual` | Gazebo + perception + `SafetyController` |
| `mapping` | `ros2 launch robo_bringup bringup.launch.py mode:=mapping` | Gazebo + perception + control + EKF + SLAM Toolbox + RViz |
| `navigation` | `ros2 launch robo_bringup bringup.launch.py mode:=navigation` | Gazebo + perception + control + EKF + Nav2 + `robo_diff_docking` + RViz |
| `slam_nav` | `ros2 launch robo_bringup bringup.launch.py mode:=slam_nav` | Simultaneous SLAM Toolbox + Nav2 + `robo_diff_docking` + RViz |
| `visualization` | `ros2 launch robo_bringup bringup.launch.py mode:=visualization` | `robot_state_publisher` + `joint_state_publisher_gui` + RViz (no Gazebo) |
| `hardware` | `ros2 launch robo_bringup bringup.launch.py mode:=hardware` | `SafetyController` only (no Gazebo) |

Add `headless:=true` to run Gazebo without its GUI (and skip RViz in preset modes), `teach_pendant:=true` to open the desktop teleop GUI, and `web_control:=true` to start `robo_diff_web_bridge` on `ws://127.0.0.1:9090`.

## Key Launch Arguments

| Argument | Default | Description |
| :--- | :--- | :--- |
| `world` | `robo_gazebo/worlds/room.sdf` | Gazebo world SDF path |
| `map` | `auto` | Map YAML path, or `auto` to match `<world_stem>.yaml` in `robo_mapping/maps/` |
| `auto_save_map` | `auto` | Periodically sync SLAM map (`slam_map_sync.py`); enabled automatically in `slam_nav` |
| `robot_namespace` | `""` | Optional ROS namespace (e.g., `robot_namespace:=robo1`) |
| `robot_name` | `robo_diff` | Gazebo entity name (overridden by `robot_namespace` if set) |
| `robot_type` | `robo_diff` | Robot type passed to `robo.urdf.xacro` |
| `use_sim_time` | `auto` | `true` when `sim:=true`, else `false` |
| `stereo_depth` | `false` | Enable `stereo_depth.py` disparity node |
| `port` | `9090` | `rosbridge_server` WebSocket port when `web_control:=true` |
| `spawn_x`, `spawn_y`, `spawn_z` | `-1.5`, `0.4`, `0.012` | Initial spawn pose in Gazebo |

### Modular URDF Attachments

Passed through `bringup.launch.py` and `gazebo.launch.py` to `robo.urdf.xacro` (all default to `true`):

- `enable_top_plate`
- `enable_ir_module`
- `enable_lidar`
- `enable_stereo_camera`
- `enable_imu`

## Common Workflows

### SLAM Mapping & Map Saving

```bash
ros2 launch robo_bringup bringup.launch.py mode:=mapping teach_pendant:=true
```

Save the generated map (named after the world so `map:=auto` resolves it automatically):

```bash
ros2 run nav2_map_server map_saver_cli \
  -f ~/robo_ws/src/common/robo_mapping/maps/room \
  --ros-args -p use_sim_time:=true
```

### Autonomous Navigation & Docking

```bash
ros2 launch robo_bringup bringup.launch.py mode:=navigation web_control:=true
```

Trigger docking or undocking from the CLI:

```bash
ros2 action send_goal /dock_robot nav2_msgs/action/DockRobot "{use_dock_id: true, dock_id: 'dock_0', navigate_to_staging_pose: true}"
ros2 action send_goal /undock_robot nav2_msgs/action/UndockRobot "{max_undocking_time: 30.0}"
```

### Multi-Robot / Namespaced Operation

Pass `robot_namespace:=robo1` to `bringup.launch.py` (and to `web_control.launch.py` if launched separately). Enter `robo1` in the web dashboard's namespace field.

### Shutdown

Press `Ctrl+C` in the launch terminal. `control.launch.py` includes an `OnProcessExit` zero-`Twist` watchdog that publishes a stop command if `safety_controller` exits unexpectedly.
