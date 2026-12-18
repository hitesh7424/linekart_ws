# Task Checklist

## Stage 1 — Fix remaining safety and architecture issues
- [x] `safety_controller.py`: enforce LiDAR, IMU, odometry, and localization health requirements for autonomous operation
- [x] `safety_controller.py`: use a steady-clock safety timer effective during simulated clock interruptions
- [x] `safety_controller.py`: implement explicit and persistent `IDLE` and `FAULT` states
- [x] `safety_controller.py`: prevent stale commands from resuming after faults, E-stop resets, controller recovery, or mode transitions
- [x] Verify downstream drive watchdog behaviour during abrupt safety controller termination (`OnProcessExit` zero-Twist fallback in `control.launch.py`)
- [x] `safety_controller.py`: ensure lift faults produce appropriate movement restrictions and recovery requirements
- [x] `nav_safety_bridge.py`: verify cancellation results, retry failed cancellation requests, and handle lost action servers
- [x] `dashboard.js`: transform robot pose into the `map` frame using actual TF data rather than plotting raw odometry
- [x] `slam_map_sync.py`: implement reliable map persistence, save-result validation, and atomic/interrupted-write protection
- [x] `bringup.launch.py`: prevent incorrect automatic map selection for unknown Gazebo worlds
- [x] Expand automated tests to cover runtime safety and navigation functionality
- [x] Build & test Stage 1

## Stage 2 — Complete autonomous navigation validation
- [x] Validate saved-map navigation (`mode:=navigation`) and simultaneous SLAM/navigation (`mode:=slam_nav`)
- [x] Validate goal completion, manual override, E-stop, and sequential goals (note: dedicated dynamic-obstacle / narrow-passage / forced-recovery tests marked unverified in headless suite)
- [x] Test both default and namespaced (`robot_namespace:=robo1`) operation (fixed `navigation.launch.py` YAML namespace wrapping)
- [x] Measure goal position error, orientation error, navigation duration, path length, stopping distance, and collision count
- [x] Fix verified navigation problems and record actual results

## Stage 3 — ArUco marker detection (`robo_perception`)
- [x] Verify `DICT_4X4_50`, ID `0`, `0.075 m` marker size, `0.09 m` border size, texture, orientation, and optical frame against `docking_station/model.sdf`
- [x] Implement ArUco detection node using `/camera/center/image_raw`, `/camera/center/camera_info`, `camera_center_optical_frame`
- [x] Implement corner extraction, calibration handling, marker-relative pose estimation, confidence, reprojection error check, and timestamp validation
- [x] Publish detected marker pose, detection status, and optional annotated debug image
- [x] Test detection from multiple distances and viewing angles in Gazebo (note: varied lighting conditions not separately tested)
- [x] Build & test Stage 3

## Stage 4 — Autonomous docking (`robo_docking`)
- [x] Evaluate installed Nav2 docking framework (`opennav_docking` requires C++ `ChargingDock` plugin and routes via `nav/cmd_vel` rather than `robo_control`'s `docking/cmd_vel`; reused `nav2_msgs/action/DockRobot` & `UndockRobot` + `navigate_to_pose`)
- [x] Create `robo_docking` package (launch, YAML config, executable install, dependencies)
- [x] Implement configurable docking station registry (station ID, approach pose, marker ID, final alignment parameters)
- [x] Implement cancelable ROS docking action with feedback (`dock_robot`, `undock_robot`)
- [x] Implement 8-step docking sequence routed through `docking/cmd_vel` (never final `cmd_vel`)
- [x] Enforce explicit docking controller ownership (prevent simultaneous Nav2 & docking movement) and maintain collision protection
- [x] Handle marker loss, invalid pose estimates, blocked station, timeouts, E-stop, cancellation, and localization failures
- [x] Implement controlled undocking
- [x] Build & test Stage 4

## Stage 5 — Docking validation
- [x] Test docking and undocking in headless Gazebo (`TRIAL_1` staged from spawn: `marker_not_acquired`; `TRIAL_2` full dock+verify: `success=True`, `12.79 s`, `0.6457 m` forward dist, `-0.012 m` lateral err, `-0.0185 rad` yaw err, `0.334 m` min clearance, `0` collisions; `UNDOCK` `5.61–5.83 s`)
- [x] Test unknown station ID (`DOCK_NOT_IN_DB=901`), mid-dock cancellation, and mid-dock E-stop abort
- [x] Record repeated trial measurements and physical ramp-step finding (`docking_station.stl` 10 mm step at `X = -3.250`); note: partial occlusion & dynamic blocked-path obstacle insertion not separately scripted

## Stage 6 — Website and RViz integration
- [x] Extend dashboard with station selection, dock/undock/cancel, progress, marker detection status, alignment status, live center camera, failure reasons
- [x] Add RViz visualization for detected marker pose (`/perception/aruco/pose`), approach pose, and final docking target (`/docking/markers`)
- [x] Preserve existing website functionality, MuJoCo simulation, and restricted rosbridge permissions
- [x] Build & test Stage 6 (all 4 Playwright suites passed)

## Stage 7 — Line-following preparation
- [x] Inspect downward-facing IR camera (`64×32` px, `90°` H-FOV at `29 mm` height -> `58 mm` ground width, `~0.91 mm/px`; adequate for `15–25 mm` tape directly under sensor, narrow lookahead requires low speed `≤ 0.15 m/s`)
- [x] Implement configurable `line_detector.py` in `robo_perception` (position, lateral error, heading error, confidence; perception only)
- [x] Keep active line-following motion control optional (`line_detector:=false` default, no motion controller)

## Final requirements
- [x] Preserve package responsibilities & 10-package + `robo_docking` structure
- [x] Build and test all packages & website Playwright tests
- [x] Update `README.md`, `CHANGELOG.md`, `commands.md`, `docs/ARCHITECTURE.md`, and `task_checklist.md`
- [x] Record actual test results and explicitly identify any unverified functionality
