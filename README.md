# Robo

A ROS 2 Lyrical workspace for the Robo mobile robot, its Gazebo room simulation, centralized safety control, EKF localization, SLAM mapping, Nav2 autonomous navigation, and browser dashboard. Maintained by @hitesh.

## Handoff for Gemini or another coding assistant

> Read `AGENTS.md` and this README first. Check `git status --short` and the files relevant to the new request. Continue from the current workspace, preserve existing edits, and update the change log and verification here before handing back.

## Package architecture

- `robo_description`: URDF/Xacro, meshes, optical frames, RViz configs, `display.launch.py`
- `robo_gazebo`: Gazebo worlds (`empty.sdf`, `room.sdf`), `room_model_v1`, `ros_gz_bridge`, entity spawner
- `robo_control`: Centralized `safety_controller.py` (velocity mux, `IDLE`/`MANUAL`/`AUTONOMOUS`/`ESTOP`/`FAULT` modes, limits, timeouts, lift interlocks)
- `robo_perception`: `stereo_depth.py` StereoSGBM depth estimation
- `robo_teleop`: `teach_pendant.py` desktop GUI
- `robo_web_bridge`: `web_control.py` + localhost-only `rosbridge_server`
- `robo_localization`: 2D EKF (`robot_localization` `ekf_node`) fusing `/odom` + `/imu/data`
- `robo_mapping`: SLAM Toolbox online async mapping, pose-graph continuation (`slam_map_sync.py`), and saved maps (`maps/room.{posegraph,data,pgm,yaml}`, `maps/room_map.{pgm,yaml}`)
- `robo_navigation`: Nav2 stack + `nav_safety_bridge.py`
- `robo_bringup`: Unified `bringup.launch.py` (`mode:=manual|mapping|navigation|slam_nav|visualization|hardware`) and integration tests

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

## Remote dashboard account and deployment

- Public explorer and browser simulation remain accessible at [robo.hitesh.sbs](https://robo.hitesh.sbs/). The live dashboard uses the [account gate](website/remote-access.js) and Cloudflare Access authenticated WebSocket at `wss://bridge.hitesh.sbs`.
- The local user services `robo-bridge-tunnel.service` and `robo-bridge-session.service` are configured and running. The account helper, [website/access-session.py](website/access-session.py), serves the protected `/login` and `/session` routes on loopback port 9091, while the ROS bridge remains on port 9090. Start simulation and web relay with `ros2 launch robo_bringup bringup.launch.py mode:=manual web_control:=true`. See [website/README.md](website/README.md) for login and service commands.
- Updated [.vercelignore](.vercelignore) to include `robo_description/urdf`, `robo_description/meshes` and `robo_gazebo/worlds/empty.sdf` after the package split. Verified clean `npm ci --include=dev --no-audit --no-fund` and `npm run build:vercel` in a temporary deployment-filtered tree.
- Verified the account helper's login redirect and session response with synthetic identity headers, the local and mocked browser access tests, four live tunnel connectors, and unauthenticated requests to the protected bridge, login and session routes redirecting to Cloudflare Access. Vercel deployment for `afbeba9` completed successfully. A clean browser verified the public CAD explorer, mobile sign-in gate, hidden dashboard and no unauthenticated ROS WebSocket. Google identity-provider setup and an authenticated remote browser drive remain unverified. The live Access login currently offers email codes.

## Unverified / open items

- Full multi-waypoint long-distance Nav2 obstacle-avoidance completion run (and live GUI RViz/Gazebo visual inspection) remains unverified in this headless session (goal acceptance, mode transition, and cancellation were verified).
- Physical hardware drivers (`mode:=hardware` boundary only) are out of scope for this milestone.

## Change log

See [CHANGELOG.md](CHANGELOG.md) for the full history of workspace changes.
