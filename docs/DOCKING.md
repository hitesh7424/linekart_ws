# Autonomous Docking & ArUco Perception

Autonomous docking combines Nav2 staging with closed-loop ArUco visual servoing, implemented in `robo_diff_perception` and `robo_diff_docking`.

## ArUco Perception (`robo_diff_perception`)

- **Node:** `scripts/aruco_detector.py` (`config/aruco_detector.yaml`)
- **Input:** `/camera/center/image_raw` and `/camera/center/camera_info` (`camera_center_optical_frame`)
- **Marker spec:** `DICT_4X4_50`, ID `0`, `0.075 m` marker size (`0.09 m` border) matching `robo_gazebo/models/docking_station/model.sdf`
- **Pose estimation:** `SOLVEPNP_IPPE_SQUARE` with timestamp validation and reprojection-error checking
- **Outputs:**
  - `perception/aruco/pose` (`geometry_msgs/msg/PoseStamped`)
  - `perception/aruco/status` (`std_msgs/msg/String`, JSON with detection, distance, yaw, confidence, reprojection error)
  - `perception/aruco/debug_image` (`sensor_msgs/msg/Image`)

## Docking Server (`robo_diff_docking`)

- **Node:** `scripts/docking_server.py` (`config/docking_stations.yaml`, `launch/docking.launch.py`)
- **Actions:** `dock_robot` (`nav2_msgs/action/DockRobot`) and `undock_robot` (`nav2_msgs/action/UndockRobot`)
- **Velocity output:** Publishes exclusively to `docking/cmd_vel` (never directly to `cmd_vel`)
- **Ownership:** Tracks explicit owner state (`IDLE | NAV2 | DOCKING | UNDOCKING`) to prevent simultaneous Nav2 and docking commands

### Station Registry (`docking_stations.yaml`)

Default station `dock_0` (`frame_id: map`, `marker_id: 0`):
- `approach_pose`: `[-1.45, -1.4553, 3.14159]`
- `dock_pose`: `[-2.2305, -1.4608, 3.14159]`
- `target_camera_dist_m`: `0.16`, `final_seat_dist_m`: `0.11`
- `approach_speed_mps`: `0.10`, `undock_distance_m`: `0.50`, `undock_speed_mps`: `0.10`
- `forward_obstacle_stop_m`: `0.18`, `rear_obstacle_stop_m`: `0.20`
- `auto_dock_on_idle`: `true` (`idle_dock_timeout_sec: 20.0`)

### Docking Sequence

1. Validate requested `dock_id` against configured stations.
2. Request `AUTONOMOUS` mode from `SafetyController`.
3. If `navigate_to_staging_pose` is true, send `NavigateToPose` to `approach_pose` (`NAV2` owner).
4. Hand off ownership to `DOCKING` and acquire ArUco marker (`acquire_timeout_sec: 5.0`).
5. Align yaw and lateral offset (`align_yaw_tol_rad: 0.08`, `lateral_tol_m: 0.06`).
6. Approach to `target_camera_dist_m` (`0.16 m`) while monitoring forward `/scan` (`0.18 m` stop).
7. Perform final seating to `final_seat_dist_m` (`0.11 m`) within `final_yaw_tol_rad` (`0.10 rad`).
8. Zero velocity and publish completion; abort cleanly on E-stop, cancellation, marker loss (`1.8 s`), or timeout (`60.0 s`).
