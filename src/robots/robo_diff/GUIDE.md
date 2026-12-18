# ROS 2 Quick Commands (`robo_diff`)

Source the workspace in each terminal first:

```bash
cd ~/robo_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
```

## 1. Launch the robot simulation

```bash
ros2 launch robo_bringup diff.launch.py
```

## 2. Move the top plate (`0.0` to `0.045` m, robot must be stationary)

Raise to max (`45 mm`):

```bash
ros2 topic pub --once /lift/command std_msgs/msg/Float64 "{data: 0.045}"
```

Lower to home (`0 mm`):

```bash
ros2 topic pub --once /lift/command std_msgs/msg/Float64 "{data: 0.0}"
```

## 3. Dock / undock the robot

Dock at `dock_0`:

```bash
ros2 action send_goal /dock_robot nav2_msgs/action/DockRobot "{use_dock_id: true, dock_id: 'dock_0', navigate_to_staging_pose: true}"
```

Undock:

```bash
ros2 action send_goal /undock_robot nav2_msgs/action/UndockRobot "{max_undocking_time: 30.0}"
```

## 4. Move robot to different rooms (`bedroom1`, `bedroom2`, `kitchen`, `hall`)

Send a Nav2 goal via `/navigate_to_pose` (`frame_id: map`):

**Hall** (`x: -1.5, y: 0.4`):
```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: -1.5, y: 0.4, z: 0.0}, orientation: {w: 1.0}}}}"
```

**Bedroom 1** (`x: -2.0, y: -2.2`):
```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: -2.0, y: -2.2, z: 0.0}, orientation: {w: 1.0}}}}"
```

**Bedroom 2** (`x: 2.0, y: 2.0`):
```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 2.0, z: 0.0}, orientation: {w: 1.0}}}}"
```

**Kitchen** (`x: 2.4, y: -1.4`):
```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 2.4, y: -1.4, z: 0.0}, orientation: {w: 1.0}}}}"
```
