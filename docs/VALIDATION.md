# Validation & Test Results

All metrics below are recorded from verified workspace test runs and documented headless Gazebo trials.

## Automated Test Suites

### ROS 2 Integration (`robo_bringup`)

Run after `colcon build --symlink-install`:

```bash
source /opt/ros/lyrical/setup.bash
source install/setup.bash
colcon test --packages-select robo_bringup
colcon test-result --verbose
```

**Latest run (post `src/common/` & `src/robots/` reorganization):** `1 test, 0 errors, 0 failures, 0 skipped` (11 packages built cleanly), covering:
- Python script compilation (`py_compile`) across all `robo_diff_*` scripts
- YAML validation for all config and map files
- Xacro/URDF expansion (`<robot name="robo_diff"`, optical frames, modular attachment toggles)
- Launch file loading for all 11 launch files
- Package dependency DAG acyclicity and `robo_gazebo` isolation from `robo_diff_control`
- Unknown world map rejection (`navigation` mode)
- `SafetyController` runtime guards (`MANUAL` -> `AUTONOMOUS` sensor gating, `FAULT` latching/reset, `IDLE` persistence, forward obstacle stop)

### Website Playwright Suites (`website/`)

```bash
cd ~/robo_ws/website
npm run build
npm test
```

**Latest run:** All 4 Playwright suites passed (mocked ROS WebSocket messages):
1. `test.mjs` — Live scan, IR, odometry, drive and 45 mm lift, stale telemetry stop, namespace, mobile layout
2. `test-dashboard.mjs` — Public explorer, protected remote sign-in, account identity, default secure bridge, sign-out
3. CAD meshes, component selection, exploded view, routes, theme, MuJoCo drive and stereo views
4. Mobile layout, portable CAD model (`Robo.html`), and simulation

## Recorded Simulation Metrics

| Subsystem | Metric | Recorded Result |
| :--- | :--- | :--- |
| EKF (`robo_diff_localization`) | Stationary drift | `0.000000 m` |
| EKF (`robo_diff_localization`) | Position / yaw diff vs. raw `/odom` | `0.0008 m` / `0.01°` |
| SLAM (`robo_diff_mapping`) | Room map resolution & size | `140 × 107` @ `0.05 m/px` |
| Nav2 (`robo_diff_navigation`) | Goal position error | `0.121–0.167 m` |
| Safety (`robo_diff_control`) | E-stop stopping distance | `1.8–5.4 mm` |
| ArUco (`robo_diff_perception`) | Reprojection error | `0.146–0.264 px` |
| Docking (`robo_diff_docking`) | Full dock duration (`TRIAL_2`) | `12.79 s` (`0` collisions, `0.334 m` min clearance) |
| Docking (`robo_diff_docking`) | Lateral / yaw error at seat | `-0.012 m` (~12 mm) / `-0.0185 rad` (~1.06°) |
| Docking (`robo_diff_docking`) | Undock duration | `5.61–5.83 s` |

## Explicitly Unverified Scope

- Physical hardware deployment (`mode:=hardware`) has not been tested on physical motors/sensors.
- Dedicated dynamic-obstacle, narrow-passage, and forced-recovery Nav2 trials were not separately scripted.
- ArUco detection under varied lighting conditions, partial marker occlusion, and dynamic blocked-path obstacle insertion during docking were not separately scripted.
- Active line-following motion control (only `line_detector.py` perception is implemented; `line_detector:=false` by default).
