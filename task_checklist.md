# Robo Development Tasks

Tracking progress across all 11 stages defined in [Prompt.md](Prompt.md).

## Stage 1 — Package restructuring and responsibility separation
- [x] Inspect all existing scripts, launch files, URDF/Xacro, and configuration files
- [x] Create `robo_perception` package and move `stereo_depth.py` + CV/NumPy/cv_bridge/message_filters deps + config/launch
- [x] Create `robo_teleop` package and move `teach_pendant.py` + config/launch
- [x] Create `robo_web_bridge` package and move `web_control.py` & `web_control.launch.py` + rosbridge deps
- [x] Clean up `robo_control` (retain/prepare for centralized control & safety)
- [x] Clean up `robo_gazebo` (remove direct launch of stereo_depth/teach_pendant and remove `robo_control` dependency)
- [x] Review `robo_description` (keep simulation-independent description separate from Gazebo plugins where practical)
- [x] Update `robo_bringup` to compose the restructured packages
- [x] Update all `package.xml`, `CMakeLists.txt`, permissions, and launch references
- [x] Build complete workspace with `colcon build` and run regression checks

## Stage 2 — Launch architecture, TF and sensor corrections
- [x] Fix `/clock` bridge for internal and external Gazebo without duplicate bridges
- [x] Propagate `use_sim_time` across all simulation-dependent nodes including RViz
- [x] Prevent `joint_state_publisher_gui` from competing with Gazebo `joint_states`
- [x] Ensure `robot_state_publisher` launches exactly once per robot
- [x] Fix hardcoded RViz topic names and fixed-frame assumptions
- [x] Verify robot namespace compatibility across launch, URDF, TF, and bridges
- [x] Establish consistent TF frame naming, optical frame conventions, and ownership
- [x] Audit IR sensor (`ir_sensor/image_raw`) and remove obsolete `/ir_sensor/scan` assumptions in web bridge, website, and docs
- [x] Verify LiDAR, IMU, wheel odometry, stereo cameras, depth, QoS, timestamps, resource paths, spawning, lift limits, and physics stability
- [x] Validate normal sim, headless sim, RViz-only, external Gazebo, and namespaced operation
- [x] Create accurate ROS topic/service/action/node/TF inventory and separate historical LineKart docs

## Stage 3 — Centralized robot control and safety
- [x] Implement centralized velocity command arbitration (`robo_control` mux/arbiter) for teleop, web, nav, docking
- [x] Implement explicit operating modes (`IDLE`, `MANUAL`, `AUTONOMOUS`, `ESTOP`, `FAULT`) with safe transitions
- [x] Implement velocity/acceleration limits, command timeouts, invalid command rejection, stale odometry detection, sensor health, controller watchdog, latched E-stop, and E-stop reset
- [x] Centralize lifting mechanism control with limits, position feedback, motion status, timeout, and drive/lift interlocks
- [x] Publish control telemetry (mode, active source, estop, readiness, faults, lift status, sensor health)
- [x] Route `robo_teleop` and `robo_web_bridge` through centralized `robo_control` interfaces
- [x] Test simultaneous sources, invalid commands, timeouts, E-stop, and lift interlocks

## Stage 4 — EKF sensor fusion and localization
- [x] Inspect `/odom` and `/imu/data` topics, types, rates, covariances, and frames
- [x] Create `robo_localization` package with 2D EKF YAML config and launch file
- [x] Configure EKF to fuse wheel odometry and IMU, publishing `/odometry/filtered` and `odom -> base_footprint` TF when enabled
- [x] Disable conflicting Gazebo `odom -> base_footprint` TF when EKF is active (preserving it when localization is disabled)
- [x] Integrate `robo_localization` into `robo_bringup` and RViz
- [x] Validate EKF in Gazebo (straight-line, rotation, square path, stationary drift) and record measurements

## Stage 5 — SLAM Toolbox and mapping
- [x] Create `robo_mapping` package with SLAM Toolbox YAML config, launch file, `maps/` dir, and RViz config
- [x] Configure online asynchronous SLAM with actual LiDAR/frame parameters and TF ownership (`map -> odom`)
- [x] Integrate `robo_mapping` into `robo_bringup`
- [x] Validate mapping, loop closure, map saving, and saved-map loading in Gazebo furnished room

## Stage 6 — Nav2 autonomous navigation
- [x] Create `robo_navigation` package with Nav2 YAML config, launch file, and RViz config
- [x] Derive robot footprint and kinematic limits from URDF and `robo_control`
- [x] Configure Map Server, AMCL, Planner, Controller, Behavior, BT Navigator, Lifecycle Manager, Costmaps, Velocity Smoother, Collision Monitor
- [x] Ensure AMCL and SLAM Toolbox never conflict on `map -> odom`
- [x] Route Nav2 velocity commands through `robo_control` autonomous input with goal cancellation on manual override / E-stop
- [x] Test navigation goals, obstacle avoidance, goal cancellation, and recovery behaviors

## Stage 7 — Unified bringup and operating modes
- [x] Extend `robo_bringup` to support Manual sim, Mapping, Autonomous nav, Visualization-only, and Future hardware boundaries
- [x] Support all required launch arguments and validate incompatible combinations with clear errors

## Stage 8 — Website and autonomous navigation integration
- [x] Preserve existing website design, Robot Explorer, manual/lift controls, sensor viz, and MuJoCo sim
- [x] Extend `robo_web_bridge` and `rosbridge_server` permissions for mapping, Nav2 `NavigateToPose`, and safety/control telemetry
- [x] Add live map, robot pose, LiDAR, raw/filtered odom, global/local paths, interactive goal selection, nav status, E-stop/reset, mode/source/health telemetry to website
- [x] Clearly distinguish live Gazebo vs browser-only MuJoCo vs future hardware
- [x] Test end-to-end website mapping/navigation/cancellation/E-stop workflow

## Stage 9 — Comprehensive architecture and code-quality audit
- [x] Audit all packages for misplaced scripts, circular deps, duplicates, unused imports, QoS/TF/namespace/sim-time issues, and hardcoded paths

## Stage 10 — Automated testing and final validation
- [x] Add automated tests (build, Python syntax/imports, xacro/URDF, launch, YAML, topics, TF, sensors, control arbitration/safety/interlocks, localization, mapping, navigation, web bridge)
- [x] Run full workspace build and all tests; record exact results

## Stage 11 — Documentation and development records
- [x] Update `README.md`, `CHANGELOG.md`, `commands.md`, package docs, architecture docs, topic/service/action/TF inventory, and troubleshooting docs
