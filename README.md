# Robo

A ROS 2 Lyrical workspace for the Robo mobile robot, its Gazebo room simulation, centralized safety control, EKF localization, SLAM mapping, Nav2 autonomous navigation, and browser dashboard. Maintained by @hitesh.

## Handoff for Gemini or another coding assistant

> Read `AGENTS.md` and this README first. Check `git status --short` and the files relevant to the new request. Continue from the current workspace, preserve existing edits, and update the change log and verification here before handing back.

## Package architecture

- **Common packages:**
  - `robo_gazebo`: Gazebo worlds (`empty.sdf`, `room.sdf`), `room_model_v1`, `docking_station`, `ros_gz_bridge`, entity spawner
  - `robo_bringup`: Unified `bringup.launch.py` (`mode:=manual|mapping|navigation|slam_nav|visualization|hardware`) and integration tests
- **Diff-drive robot packages (`src/diff_robo/`):**
  - `diff_robo_description`: URDF/Xacro (`diff_robo`, extensible to `mecc_robo` / `arm_robo`), `config/robot_modules.yaml`, configurable attachment args (`enable_top_plate`, `enable_ir_module`, `enable_lidar`, `enable_stereo_camera`, `enable_imu`), meshes, optical frames, RViz configs, `display.launch.py`
  - `diff_robo_control`: Centralized `safety_controller.py` (velocity mux, `IDLE`/`MANUAL`/`AUTONOMOUS`/`ESTOP`/`FAULT` modes, limits, timeouts, lift interlocks)
  - `diff_robo_perception`: `stereo_depth.py`, `depth_visualizer.py`, `aruco_detector.py` (center wide camera ArUco pose), and `line_detector.py` (IR line-following preparation)
  - `diff_robo_teleop`: `teach_pendant.py` desktop GUI (jog, safe-movement LiDAR toggle, lift, E-stop, waypoints, Dock/Undock/Cancel, MANUAL & fault reset)
  - `diff_robo_web_bridge`: `web_control.py` + localhost-only `rosbridge_server`
  - `diff_robo_localization`: 2D EKF (`robot_localization` `ekf_node`) fusing `/odom` + `/imu/data`
  - `diff_robo_mapping`: SLAM Toolbox online async mapping, pose-graph continuation (`slam_map_sync.py`), and saved maps (`maps/room.{posegraph,data,pgm,yaml}`, `maps/room_map.{pgm,yaml}`)
  - `diff_robo_navigation`: Nav2 stack + `nav_safety_bridge.py`
  - `diff_robo_docking`: Autonomous ArUco-guided docking & undocking (`dock_robot`, `undock_robot`) via `docking/cmd_vel`

See [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) for the full topic/service/action/TF inventory.

## Run the current setup

See [commands.md](commands.md) for build, test, manual simulation, SLAM mapping, map saving, Nav2 autonomous navigation, and website commands. See [website/README.md](website/README.md) for website builds and Playwright tests.

## Verified in this milestone

- `colcon build --symlink-install`: all 10 ROS 2 packages built cleanly.
- `colcon test --packages-select robo_bringup`: passed (`1 test, 0 errors, 0 failures, 0 skipped` covering Python compile, YAML configs, xacro/URDF, all 10 launch files, and dependency DAG).
- `SafetyController` functional test: verified velocity clamping (`0.33 m/s`), `teleop` > `web` priority, `0.35 s` timeout, latched E-stop/reset, and lift/drive interlocks.
- Headless Gazebo EKF validation: `STATIONARY_DRIFT_M: 0.000000`, `DIFF_XY_M: 0.0008`, `DIFF_YAW_DEG: 0.01` vs raw `/odom`.
- Headless Gazebo SLAM validation: `/map` published (`140x107 @ 0.05 m/pix`) and saved to `src/robo_mapping/maps/room_map.{pgm,yaml}`.
- Headless Gazebo Nav2 validation: `NavigateToPose` action ready, goal accepted, automatic `AUTONOMOUS` mode transition, and goal cancellation verified.
- Website `npm run build && npm test`: all 4 Playwright suites passed (including interactive map goal, `NavigateToPose`, cancel, E-stop, `/ir_sensor/image_raw`, MuJoCo, and portable build).
- `mode:=slam_nav` map load & update: verified `slam_map_sync.py` periodically saves `src/robo_mapping/maps/room.{posegraph,data,yaml,pgm}` (and symlinks into `install/robo_mapping/share/robo_mapping/maps/`), and verified subsequent `ros2 launch robo_bringup bringup.launch.py mode:=slam_nav` loads `room.posegraph`/`room.data` into `async_slam_toolbox_node` to continue mapping.
- `colcon test --packages-select robo_bringup` after adding `slam_map_sync.py` (`1 test, 0 errors, 0 failures, 0 skipped`).
- Added center Raspberry Pi Camera Module 3 Wide sensor (`camera_center_link` / `/camera/center/image_raw`, `1280x720`, `102°` H-FOV, `0.05 m` near clip) inside `robo_description/urdf/sensors/stereo_camera.xacro`, bridged in `robo_gazebo/launch/gazebo.launch.py`, and lowered/resized `docking_station` `aruco_marker_visual` to `z = 0.075 m`, `0.09 m × 0.09 m` (`75 mm` marker + `7.5 mm` border) in `robo_gazebo/models/docking_station/model.sdf`. Verified `colcon test --packages-select robo_bringup` (`1 test, 0 errors, 0 failures, 0 skipped`) and `/camera/center/camera_info` (`1280x720`, `fx=518.26`).
- **Stage 1 safety & architecture fixes**: Enforced `odom`/`joints`/`scan`/`imu`/`localization` health in `safety_controller.py` for `AUTONOMOUS`, switched safety timer to `STEADY_TIME`, added persistent `IDLE` & latched `FAULT` (`control/fault_reset`), prevented stale command resume, added manual LiDAR forward/rear obstacle-stop guard (`0.23 m` / `7 cm` front clearance, `±35°` sectors, rotation allowed), added `OnProcessExit` zero-Twist watchdog in `control.launch.py`, added cancel verification/retry in `nav_safety_bridge.py`, transformed robot pose via `/tf` in `dashboard.js`, made `slam_map_sync.py` atomic with CRC32 map-content change detection, and removed silent `room.yaml` fallback for unknown worlds in `bringup.launch.py`.
- **Stage 2 autonomous navigation validation**: Verified headless `mode:=navigation` (`GOAL_1`: `3.52 s`, `0.121 m`, `1.34°`, `0` collisions; `GOAL_2`: `4.73 s`, `0.152 m`, `1.58°`, `0` collisions; E-stop stopping dist `0.0054 m`), `mode:=slam_nav` (`GOAL_1`: `3.82 s`, `0.16 m`, `0.71°`; `GOAL_2`: `4.79 s`, `0.167 m`, `6.69°`, `0` collisions), and namespaced `robot_namespace:=robo1` (`GOAL_1`: `3.21 s`, `0.15 m`, `0.5°`; `GOAL_2`: `4.70 s`, `0.158 m`, `6.67°`; E-stop dist `0.0018 m`) after fixing YAML namespace wrapping in `navigation.launch.py`.
- **Stage 3–5 ArUco detection & autonomous docking**: Verified `aruco_detector.py` (`reprojection_error_px`: `0.146–0.264 px`, `0.2235–0.4811 m`). Built `robo_docking` (`DockRobot` / `UndockRobot`, plus `auto_dock_on_idle` after `20.0 s` idle) and verified in headless Gazebo (`mode:=navigation` `TRIAL_2_DOCK`: `12.79 s`, `0.6457 m` forward dist, `-0.012 m` lateral err, `-0.0185 rad` yaw err, `0` collisions; `mode:=slam_nav` `/dock_robot` `dock_0`: `SUCCEEDED`, `docked_pose_verified`; `UNDOCK`: `5.61–5.83 s`; unknown station, cancel, and E-stop abort passed). Updated `docking_station/model.sdf` collision to back-wall only and configured final `dock_pose: [-2.2305, -1.4608, 3.14159]` (`target_camera_dist_m: 0.16 m` + `final_seat_dist_m: 0.11 m` seating move).
- **Stage 6–7 website, RViz & IR line-following**: Added docking controls, live `/camera/center/image_raw` view, and `/docking/markers` + `/perception/aruco/pose` RViz displays; all 4 Playwright suites passed (`npm run build && npm test`). Added `line_detector.py` (perception-only) after inspecting the `64×32` IR camera (`~0.91 mm/px`, `58 mm` ground width).
- **Full build & integration test**: `colcon build --symlink-install` (all 11 packages after `src/diff_robo/diff_robo_*` restructuring) and `colcon test --packages-select robo_bringup` (`1 test, 0 errors, 0 failures, 0 skipped`).

## Remote dashboard account and deployment

- Public explorer and browser simulation remain accessible at [robo.hitesh.sbs](https://robo.hitesh.sbs/). The live dashboard uses the [account gate](website/remote-access.js) and Cloudflare Access authenticated WebSocket at `wss://bridge.hitesh.sbs`.
- The local user services `robo-bridge-tunnel.service` and `robo-bridge-session.service` are configured and running. The account helper, [website/access-session.py](website/access-session.py), serves the protected `/login` and `/session` routes on loopback port 9091, while the ROS bridge remains on port 9090. Start simulation and web relay with `ros2 launch robo_bringup bringup.launch.py mode:=manual web_control:=true`. See [website/README.md](website/README.md) for login and service commands.
- Updated [.vercelignore](.vercelignore) to include `robo_description/urdf`, `robo_description/meshes` and `robo_gazebo/worlds/empty.sdf` after the package split. Verified clean `npm ci --include=dev --no-audit --no-fund` and `npm run build:vercel` in a temporary deployment-filtered tree.
- Verified the account helper's login redirect and session response with synthetic identity headers, the local and mocked browser access tests, four live tunnel connectors, and unauthenticated requests to the protected bridge, login and session routes redirecting to Cloudflare Access. Vercel deployment for `afbeba9` completed successfully. A clean browser verified the public CAD explorer, mobile sign-in gate, hidden dashboard and no unauthenticated ROS WebSocket. Google identity-provider setup succeeded in Cloudflare, and a fresh browser verified that the deployed Robo sign-in button reaches the official Google OAuth account page. Both tunnel and account services were active with four connectors, the public site returned 200, and unauthenticated session requests returned 302. Authenticated dashboard sign-in and a remote drive remain to be confirmed; the ROS bridge must be running for telemetry and motion.

## Unverified / open items

- Full multi-waypoint long-distance Nav2 obstacle-avoidance completion run (and live GUI RViz/Gazebo visual inspection) remains unverified in this headless session (goal acceptance, mode transition, and cancellation were verified).
- Physical hardware drivers (`mode:=hardware` boundary only) are out of scope for this milestone.

## Change log

See [CHANGELOG.md](CHANGELOG.md) for the full history of workspace changes.
