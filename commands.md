# Robo simulation & navigation commands

## Build & test

```bash
cd ~/robo_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select robo_bringup
colcon test-result --verbose
```

## 1. Manual simulation

```bash
ros2 launch robo_bringup bringup.launch.py mode:=manual
# or headless / with teach pendant:
ros2 launch robo_bringup bringup.launch.py sim:=true headless:=true teach_pendant:=true
```

## 2. SLAM Mapping

```bash
ros2 launch robo_bringup bringup.launch.py mode:=mapping teach_pendant:=true
```

Save the generated map (named after the world, e.g. `room` or `empty`, so `map:=auto` loads it automatically):

```bash
ros2 run nav2_map_server map_saver_cli -f ~/robo_ws/src/robots/robo_diff/robo_diff_mapping/maps/room --ros-args -p use_sim_time:=true
```

## 3. Autonomous Navigation (Nav2)

```bash
# Saved-map navigation (AMCL + map_server):
ros2 launch robo_bringup bringup.launch.py mode:=navigation
# Simultaneous SLAM mapping + autonomous navigation:
ros2 launch robo_bringup bringup.launch.py mode:=slam_nav
# or with a custom map:
ros2 launch robo_bringup bringup.launch.py sim:=true navigation:=true rviz:=true map:=/path/to/map.yaml
# Autonomous docking & undocking (while navigation/slam_nav is running):
ros2 action send_goal /dock_robot nav2_msgs/action/DockRobot "{use_dock_id: true, dock_id: 'dock_0', navigate_to_staging_pose: true}"
ros2 action send_goal /undock_robot nav2_msgs/action/UndockRobot "{max_undocking_time: 30.0}"
```

## 4. Visualization-only (URDF + RViz)

```bash
ros2 launch robo_bringup bringup.launch.py mode:=visualization
```

## 5. Website ROS Bridge & Dashboard

Terminal 2 (ROS bridge):

```bash
cd ~/robo_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch robo_web_bridge web_control.launch.py
```

Terminal 3 (Website):

```bash
cd ~/robo_ws/website
npm ci
npm run dev -- --host 127.0.0.1 --port 5173
```

Open [Robo Explorer](http://127.0.0.1:5173/) or [Dashboard](http://127.0.0.1:5173/#dashboard) and connect to `ws://127.0.0.1:9090`.

For namespaced simulation, append `robot_namespace:=robo1` to the ROS launch commands and enter `robo1` in the dashboard.

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the full topic/service/action/TF inventory and [website/README.md](website/README.md) for website build and Playwright tests.
