# Troubleshooting

## Build & Package Discovery

- **`colcon` cannot find packages or uses stale paths:**
  Clean build artifacts and rebuild:
  ```bash
  cd ~/robo_ws
  rm -rf build install log
  source /opt/ros/lyrical/setup.bash
  colcon build --symlink-install
  source install/setup.bash
  ```
- **Missing ROS dependencies:**
  Run `rosdep install --from-paths src --ignore-src -r -y` after sourcing `/opt/ros/lyrical/setup.bash`.

## Navigation & Mapping

- **Error: `Navigation requires an existing map YAML file for world "..."`:**
  `bringup.launch.py` rejects `mode:=navigation` when `map:=auto` does not match a saved `<world>.yaml` in `robo_diff_mapping/maps/`. Pass `map:=/path/to/map.yaml` or run `mode:=slam_nav`.
- **TF / `odom -> base_footprint` conflict:**
  When `localization:=true` (default in `mapping`, `navigation`, `slam_nav`), Gazebo's `publish_odom_tf` is automatically disabled so `ekf_filter_node` owns `odom -> base_footprint`. Do not launch `gazebo.launch.py` with `publish_odom_tf:=true` alongside `localization.launch.py`.

## Safety & Motion

- **Robot does not move in `MANUAL` or `AUTONOMOUS`:**
  Inspect `control/status` (`ros2 topic echo /control/status`):
  - If `ESTOP`, clear `control/estop` and call the reset service.
  - If `FAULT`, verify `odom`, `joint_states`, `scan`, `imu/data`, and `odometry/filtered` are publishing, then call `control/fault_reset`.
  - If `manual_obstacle_stop` is active, forward velocity is blocked within `0.23 m` of an obstacle (rotation or reverse remains allowed).

## Web Dashboard & Bridge

- **Dashboard shows "Bridge disconnected":**
  Ensure `web_control:=true` (or `ros2 launch robo_diff_web_bridge web_control.launch.py`) is running, the URL is `ws://127.0.0.1:9090`, and the dashboard `robot_namespace` matches the ROS launch.
- **Remote `wss://bridge.hitesh.sbs` fails:**
  Check `systemctl --user status robo-bridge-tunnel.service robo-bridge-session.service` on the ROS host and re-authenticate via Cloudflare Access.
- **Playwright `npm test` cannot find Chrome:**
  Set `CHROME_PATH=/path/to/chrome` before running `npm test`.
