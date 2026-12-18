# Changelog

All workspace change log entries are preserved here.

### `src/common/` & `src/robots/` Reorganization (`robo_diff`) (2026-12-18)

- Moved `robo_diff_mapping` into `src/common/robo_mapping` (`robo_mapping`) as a common workspace package.
- Added dedicated `src/common/robo_bringup/launch/diff.launch.py` for `robo_diff` and made `bringup.launch.py` a `robot_type` dispatcher.
- Reorganized `src/` into `src/common/` (`robo_bringup`, `robo_gazebo`) and `src/robots/` (`robo_diff/`, `robo_mecc/`, `robo_mani/`, `robo_dron/`).
- Renamed `diff_robo_*` packages to `robo_diff_*` (`robo_diff_description`, `robo_diff_control`, `robo_diff_perception`, `robo_diff_localization`, `robo_diff_mapping`, `robo_diff_navigation`, `robo_diff_docking`, `robo_diff_teleop`, `robo_diff_web_bridge`), and updated URDF `<robot name="robo_diff">`, `robot_type:=robo_diff`, launch files, `package.xml`, and `CMakeLists.txt`.
- Updated `website/` (`description.mjs`, `model.js`, `simulation.js`, `index.html`, `README.md`), `.vercelignore`, `test_workspace_integration.py` (`WS_SRC`, `COMMON_SRC`, `ROBOTS_SRC`, `DIFF_SRC`), `docs/ARCHITECTURE.md`, and `commands.md`.
- Restructured `docs/` with `README.md`, `INSTALLATION.md`, `USAGE.md`, `WEB_DASHBOARD.md`, `SAFETY.md`, `DOCKING.md`, `VALIDATION.md`, `TROUBLESHOOTING.md`, and `ROADMAP.md`, and linked them from the root showcase `README.md`.

### `diff_robo` Package Restructuring & Modular Attachments (2026-12-18)

- Moved all diff-drive robot packages into `src/diff_robo/` and renamed them from `robo_*` to `diff_robo_*` (`diff_robo_description`, `diff_robo_control`, `diff_robo_perception`, `diff_robo_localization`, `diff_robo_mapping`, `diff_robo_navigation`, `diff_robo_docking`, `diff_robo_teleop`, `diff_robo_web_bridge`), keeping `robo_bringup` and `robo_gazebo` as common workspace packages.
- Renamed the URDF/Gazebo robot entity to `diff_robo` and added modular attachment flags (`enable_top_plate`, `enable_ir_module`, `enable_lidar`, `enable_stereo_camera`, `enable_imu`) in `diff_robo_description`, `robo_gazebo`, and `robo_bringup`.
- Updated `website/` (`description.mjs`, `model.js`, `index.html`, `README.md`), `.vercelignore`, and `test_workspace_integration.py` for the new `src/diff_robo/diff_robo_*` layout.

### Safety Hardening, Navigation Validation, ArUco Docking, Web/RViz & Line-Following Prep (2026-12-18)

- **Stage 1 (Safety & architecture)**: Enforced `odom`, `joints`, `scan`, `imu`, and `odometry/filtered` health for `AUTONOMOUS` mode in `safety_controller.py`; switched safety timer to `STEADY_TIME`; added persistent `IDLE` and latched `FAULT` (`control/fault_reset`); blocked stale command buffering during `IDLE`/`FAULT`/`ESTOP`; added `OnProcessExit` zero-`Twist` watchdog in `control.launch.py`; added cancellation verification and retries in `nav_safety_bridge.py`; added `/tf` `map` frame pose resolution in `website/dashboard.js`; made `slam_map_sync.py` atomic with temp staging and YAML/PGM validation; removed silent `room.yaml` fallback for unknown worlds in `bringup.launch.py`; expanded `test_workspace_integration.py`.
- **Stage 2 (Nav2 validation)**: Validated `mode:=navigation`, `mode:=slam_nav`, and `robot_namespace:=robo1` in headless Gazebo; fixed YAML namespace wrapping in `robo_navigation/launch/navigation.launch.py`.
- **Stage 3 (ArUco perception)**: Added `aruco_detector.py` and `aruco_detector.yaml` in `robo_perception` (`DICT_4X4_50`, ID `0`, `0.075 m`, `SOLVEPNP_IPPE_SQUARE`, reprojection error & timestamp checks, `/perception/aruco/pose`, `/perception/aruco/status`, `/perception/aruco/debug_image`).
- **Stage 4–5 (Autonomous docking)**: Created `robo_docking` (`docking_server.py`, `docking_stations.yaml`, `docking.launch.py`) using `nav2_msgs/action/DockRobot` & `UndockRobot` routed through `docking/cmd_vel` with forward/rear `/scan` collision checks; validated docking, undocking, cancellation, unknown station rejection, and E-stop abort in headless Gazebo.
- **Stage 6–7 (Web/RViz & line-following prep)**: Added docking controls and live center camera canvas to `website/index.html` + `website/dashboard.js`, added `/docking/markers` and `/perception/aruco/pose` to `navigation.rviz`, and added `line_detector.py` + `line_detector.yaml` in `robo_perception`.

### Modularization, Centralized Safety, EKF, SLAM, Nav2 & Web Integration (2026-12-18)

- **Package restructuring (Stage 1)**: Split `stereo_depth.py` into `robo_perception`, `teach_pendant.py` into `robo_teleop`, and `web_control.py` + `web_control.launch.py` into `robo_web_bridge`. Removed direct launching of application nodes and `robo_control` dependency from `robo_gazebo`.
- **Launch, TF & sensor fixes (Stage 2)**: Enabled `/clock` bridging for both internal and external Gazebo with `bridge_clock` deduplication; propagated `use_sim_time` to `display.launch.py` (including RViz) and `web_control.launch.py`; prevented `joint_state_publisher_gui` from running alongside Gazebo; added namespace-aware RViz config generation; added `camera_left_optical_frame` and `camera_right_optical_frame` in `stereo_camera.xacro`; replaced obsolete `/ir_sensor/scan` references with `/ir_sensor/image_raw` in `web_control.launch.py`, `website/dashboard.js`, `website/index.html`, `website/model.js`, and `website/test-dashboard.mjs`; marked `docs/COMMANDS.md` as historical LineKart reference.
- **Centralized control & safety (Stage 3)**: Implemented `SafetyController` (`src/robo_control/scripts/safety_controller.py`, `config/control.yaml`, `launch/control.launch.py`) as sole publisher of `cmd_vel` and `top_plate/position`, with priority arbitration (`teleop` > `web` > `joy` > `docking` > `nav`), `IDLE`/`MANUAL`/`AUTONOMOUS`/`ESTOP`/`FAULT` modes, velocity & slew-rate limits (`0.33 m/s`, `2.0 rad/s`), 350 ms manual timeout, latched E-stop + reset, lift/drive interlocks, and `control/status` JSON telemetry. Updated `teach_pendant.py` and `web_control.py` to route through `teleop/cmd_vel`, `web/cmd_vel`, and `lift/command`.
- **EKF sensor fusion (Stage 4)**: Created `robo_localization` (`config/ekf.yaml`, `launch/localization.launch.py`, `rviz/localization.rviz`) using `robot_localization` `ekf_node` (activated via `nav2_lifecycle_manager` with `bond_timeout: 0.0` and `base_link_frame_output: base_footprint`). Disabled Gazebo's `odom -> base_footprint` TF bridge when localization is active. Verified in headless Gazebo: `STATIONARY_DRIFT_M: 0.000000`, `DIFF_XY_M: 0.0008`, `DIFF_YAW_DEG: 0.01` vs raw `/odom`.
- **SLAM Toolbox mapping (Stage 5)**: Created `robo_mapping` (`config/mapper_params_online_async.yaml`, `launch/mapping.launch.py`, `rviz/mapping.rviz`, `maps/`). Validated in headless Gazebo `room.sdf` (`MAP_UPDATES: 7`, `140x107 @ 0.05 m/pix`) and saved `src/robo_mapping/maps/room_map.{pgm,yaml}`.
- **Nav2 autonomous navigation (Stage 6)**: Created `robo_navigation` (`config/nav2_params.yaml`, `launch/navigation.launch.py`, `scripts/nav_safety_bridge.py`, `rviz/navigation.rviz`) with `map_server`, `amcl`, `planner_server`, `controller_server` (`RegulatedPurePursuitController`), `behavior_server`, `bt_navigator`, `velocity_smoother`, `collision_monitor`, and `nav_safety_bridge.py` routing via `nav/cmd_vel`. Validated `NavigateToPose` goal acceptance, automatic `AUTONOMOUS` mode transition, and goal cancellation in headless Gazebo.
- **Unified bringup (Stage 7)**: Extended `robo_bringup/launch/bringup.launch.py` with `mode` presets (`manual`, `mapping`, `navigation`, `visualization`, `hardware`), `use_sim_time:=auto`, and validation against `mapping:=true` + `navigation:=true` or missing map files.
- **Website integration (Stage 8)**: Extended `web_control.launch.py` rosbridge globs and added `website/nav-map.js` + safety/mode/E-stop/Nav2 UI in `website/index.html`, `website/dashboard.css`, and `website/dashboard.js`. Rebuilt website (`npm run build`) and passed all 4 Playwright test suites (`npm test`).
- **Tests & docs (Stages 9–11)**: Added `src/robo_bringup/test/test_workspace_integration.py` (`colcon test`: 1 test / 5 cases passed, 0 failures), `docs/ARCHITECTURE.md`, and updated `commands.md`, `README.md`, and `tasks.md`.
- **Gazebo depth sensor**: Added `ar0144_depth` (`type="depth_camera"`, `640x400`, `R_FLOAT32`, `0.15–10.0 m`) in `stereo_camera.xacro`, bridged `/camera/depth/image_raw` and `/camera/depth/camera_info` in `gazebo.launch.py`, and added `depth_visualizer.py` in `robo_perception` to publish `/camera/depth/image_vis` for RViz (defaulting `stereo_depth:=false` in `bringup.launch.py`).
- **World-named maps & SLAM+Nav2**: Added `mode:=slam_nav` (`use_slam:=true` in `navigation.launch.py`), saved `room.{pgm,yaml}` and `empty.{pgm,yaml}` in `robo_mapping/maps/`, and set `map:=auto` in `bringup.launch.py` to automatically select `<world_name>.yaml`.
- **Docking station & ArUco marker**: Exported `dockinig_station` from SolidCraft into `src/robo_gazebo/models/docking_station/`, added a `150 mm × 150 mm` `DICT_4X4_50` ID `0` ArUco marker (`180 mm` with quiet zone) at `(-3.898, -1.0553, 0.21) m`, and included `model://docking_station` in `room.sdf`.

- Moved the simulation and dashboard launch commands into [commands.md](commands.md). Checked the README link and compared the commands with the existing launch files.

### Factory simulation

- [Factory world](src/linekart/worlds/factory.sdf) and [factory launch](src/linekart/launch/factory.launch.py) provide a straight aisle, two blue loading bays, and two orange unloading bays. The robot starts beneath the rack at Load 1.
- The original [station behavior](src/linekart/src/factory_stations.cpp) checked that the robot and rack were stationary in the same bay, then spawned or removed four loose 2 kg boxes.
- The initial rack used the supplied `rack.dae` visual with shelf, post, and pickup-plate collisions. The factory launch uses a simplified lift platform collision and lift gains tuned for the payload through [the robot description](src/linekart/urdf/lifter_wrapper.urdf.xacro). Lift targets are 0.17 m for pickup and 0 m for set-down.
- Verified the SDF and ROS build. Drove both routes from loading through lifting, carrying, and unloading in Gazebo. All four boxes disappeared at the unload bay on each route, and the empty rack was set back down. The second run started the robot and rack at Load 2 in a temporary test world. One temporary test client crashed during shutdown after reporting the successful checks.

### Rack collision update

- The [rack collision model](src/linekart/models/factory_rack_empty/model.sdf) uses a single 4 × 2 × 0.6 m cuboid for the rack body above the legs. A thin footprint collider supports it on the floor. The [factory plugin](src/linekart/src/factory_stations.cpp) filters that support out of LineKart's collisions so the lowered lift can dock underneath.
- The four 2 kg boxes now spawn on the top surface of the rack. The solid body fills the space between the shelves.
- Validated the SDF and built the ROS package. In a separate Gazebo run, LineKart started beneath the rack, lifted it with all four boxes on top, drove to Unload 1, and set the empty rack back on the floor.
- Rebuild and relaunch Gazebo using [commands.md](commands.md) to load the updated geometry. Relaunching starts a new factory session at Load 1.

### Reusable empty and loaded racks

- The [empty rack](src/linekart/models/factory_rack_empty/model.sdf) and [loaded rack](src/linekart/models/factory_rack_loaded/model.sdf) are separate Gazebo models. The loaded model shares the empty rack's geometry and has four secured 2 kg boxes. The assemblies weigh 8 kg and 16 kg respectively.
- The factory starts with the empty model. The loading and unloading bays swap variants at the rack's current pose once LineKart and the rack are stationary. The station removes the outgoing entity before spawning its replacement.
- To reuse them in another world, include `model://linekart/models/factory_rack_empty` or `model://linekart/models/factory_rack_loaded`. Put the parent of the `linekart` package share directory on `GZ_SIM_RESOURCE_PATH` when launching outside this workspace's Gazebo launch.
- The ROS web bridge keeps the dashboard's rack ID stable across swaps. The dashboard projects the loaded model's cargo positions from the rack frame onto the factory map.
- Validated both SDFs and the installed factory world. The Gazebo Load 1 to Unload 1 run verified both swaps preserved the rack pose, LineKart carried the loaded rack, and the empty rack returned to the floor. The live bridge reported all four cargo poses, and the website build and browser tests passed.
- The models are installed with the ROS package. Relaunch the factory and web bridge with [commands.md](commands.md) to use the new models in the desktop session.

### Website and ROS controls

- The [dashboard](website/dashboard.js) controls the single factory LineKart and shows live drive speed, turn rate, lift height, robot and rack poses, and cargo. The [factory map](website/factory-map.js) reads the bay layout from the shared SDF. The separate browser line-following demo gets its model and worlds from `website/demo/`.
- [Web control launch](src/linekart/launch/web_control.launch.py) starts the loopback-only rosbridge server and [ROS control node](src/linekart/scripts/web_control.py). That node preserves model names from native Gazebo pose messages and publishes the named poses to `/linekart/web/poses`.
- The browser sends drive and lift requests on `/linekart/web/drive` and `/linekart/web/lift`. The ROS node checks that factory pose data is fresh and forwards valid commands to `/cmd_vel` and `/lift_pid_controller/lift_platform_joint/position`. Drive requests are limited to 0.8 m/s and 0.7 rad/s. The ROS node sends zero velocity after 450 ms without a drive update.
- Verified `npm run build` and `npm test`, including the mocked dashboard controls, mobile layout, and portable browser demo. The live browser raised and lowered the platform, drove LineKart, and stopped it on key release. Dropping a localhost WebSocket while driving produced a zero-velocity ROS command after 0.479 s.

### Factory SLAM and Nav2

- [Factory launch](src/linekart/launch/factory.launch.py) accepts `navigation:=true` to bring up [SLAM Toolbox and the Nav2 navigation servers](src/linekart/launch/nav2_slam.launch.py). Use `use_rviz:=true` to send goals from RViz or `headless:=true` to run without Gazebo's window.
- A dedicated clock bridge forwards the factory world’s simulation clock to ROS `/clock`. Navigation mode uses wheel odometry and a single `odom → base_footprint` TF source. The factory LiDARs can see 30 m to cover the room. SLAM uses the front-left scan. Nav2 uses the SLAM map for global planning and both wide-angle LiDARs for local obstacle checking, with a footprint sized for the rack. The velocity smoother sends unstamped Twist commands to the existing Gazebo bridge.
- Verified the package build and a headless Gazebo run. SLAM published a map, Nav2 activated, and LineKart met a 2.5 m navigation goal while carrying the four-box rack. The check used an isolated ROS domain and the temporary Nav2 package prefix. RViz and a complete bay-to-bay mission are still unverified with Nav2.
- The system-installed Lyrical Nav2 packages are now available on this laptop. The factory launch scopes Gazebo’s RViz option so `navigation:=true use_rviz:=true` opens the navigation RViz window.
- See [commands.md](commands.md#slam-and-nav2) for dependencies and startup. Goal selection and lift operation remain operator-controlled. Loading and unloading remain automatic at the bays.

### Dual-LiDAR scan merger for SLAM

- Added [the dual-LiDAR merger node](src/linekart/scripts/dual_lidar_merger.py) and installed it via [CMakeLists](src/linekart/CMakeLists.txt). It merges `/chassis_lidar/front_left/scan` and `/chassis_lidar/rear_right/scan` into a 360-degree `/scan` in `base_footprint`, with a rectangular exclusion box (`exclude_half_x:=1.05`, `exclude_half_y:=0.90`) and `block_rays_through_box:=true` so rays do not cross the robot body.
- Wired the merger into [the Nav2/SLAM launch](src/linekart/launch/nav2_slam.launch.py), [factory launch](src/linekart/launch/factory.launch.py), and [Nav2/SLAM parameters](src/linekart/config/nav2_params.yaml) (`slam_toolbox.scan_topic: /scan`, RViz `/scan` un-remapped). Added `2.0` s `sigterm_timeout`/`sigkill_timeout` on the Nav2/SLAM launch nodes and `SIGTERM` handling in `dual_lidar_merger.py`.
- Supports two selectable modes via `merge_mode`:
  - `ros2 launch linekart factory.launch.py navigation:=true use_rviz:=true merge_mode:=closest` (default; keeps the nearest valid hit per angular bin outside the exclusion box)
  - `ros2 launch linekart factory.launch.py navigation:=true use_rviz:=true merge_mode:=diagonal_split` (splits ownership along the diagonal between `front_left` and `rear_right` so the two LiDARs never overlap)
- Added dynamic rack detection and OBB footprint/leg-masking in [the dual-LiDAR merger node](src/linekart/scripts/dual_lidar_merger.py) and pointed `local_costmap` in [Nav2/SLAM parameters](src/linekart/config/nav2_params.yaml) at `/scan` with an unloaded chassis footprint (`2.04 × 1.44 m`). When `lift_platform_joint >= 0.08 m` and `/lift/distance/*` detects the rack overhead, the merger clusters the 4 rack legs in `base_footprint`, fits the shifted/rotated oriented bounding box (OBB), masks the 4 leg circles (`0.28 m` radius) out of `/scan`, and publishes the rotated rack `Polygon` to `/local_costmap/footprint` and `/global_costmap/footprint`; lowering the lift reverts to the chassis footprint.
- Verified `colcon build --packages-select linekart`, `ros2 launch linekart factory.launch.py --show-args`, synthetic unit tests for `segment_intersects_box`, `closest`/`diagonal_split` modes, and dynamic misaligned (`+0.18 m, -0.12 m, +8°`) 4-leg OBB latching, masking, and unlatching. Live Gazebo + Nav2 rack-carrying navigation is unverified.

### RViz lift platform panel

- Added the `linekart/LiftPanel` RViz panel plugin ([header](src/linekart/src/lift_panel.hpp), [implementation](src/linekart/src/lift_panel.cpp), [pluginlib manifest](src/linekart/plugins_description.xml)) built into `liblinekart_rviz_plugins.so` via [CMakeLists](src/linekart/CMakeLists.txt) and [package.xml](src/linekart/package.xml).
- The panel displays live `lift_platform_joint` height from `/joint_states`, provides **Lift Up (0.17 m)** and **Lower (0.00 m)** buttons plus a `0.00–0.18 m` slider/spinbox, and publishes `std_msgs/msg/Float64` commands to `/lift_pid_controller/lift_platform_joint/position`.
- Created [the Nav2 factory RViz config](src/linekart/rviz/nav2_factory.rviz) (based on `nav2_default_view.rviz` with `Lift Platform` added) and wired it into [the Nav2/SLAM launch](src/linekart/launch/nav2_slam.launch.py).
- Verified `colcon build --packages-select linekart` compiles `liblinekart_rviz_plugins.so` and installs `plugins_description.xml` and `nav2_factory.rviz`. Live RViz GUI interaction with Gazebo is unverified.

### Factory obstacles, timed rack lifecycle, and RViz bay goals

- Added 6 static obstacles (`obstacle_pillar_left`, `obstacle_pillar_right`, `obstacle_crate_north`, `obstacle_crate_south`, `obstacle_pallet_east`, `obstacle_pallet_west`) to [the factory world](src/linekart/worlds/factory.sdf#L204-L287), placed clear of all four bays and leaving aisle corridors navigable for the `4 × 2 m` rack.
- Updated [the factory stations plugin](src/linekart/src/factory_stations.cpp) to support multiple `factory_rack_*` models simultaneously:
  - **Loading bays (`load_1`, `load_2`)**: only once no `factory_rack_*` model remains in the world (after the previous rack has completely disappeared), a new empty rack spawns `10 s` later at a clear loading bay, stays empty for `5 s`, and then swaps to a loaded rack.
  - **Unloading bays (`unload_1`, `unload_2`)**: a loaded rack swaps to an empty rack after `5 s` stationary, stays empty for `5 s` (`10 s` total), and then disappears.
- Updated `linekart/LiftPanel` ([header](src/linekart/src/lift_panel.hpp), [implementation](src/linekart/src/lift_panel.cpp)) and [the Nav2 factory RViz config](src/linekart/rviz/nav2_factory.rviz) to publish `visualization_msgs/msg/MarkerArray` bay markers (`Load 1`, `Load 2`, `Unload 1`, `Unload 2`) on `/factory/bay_markers` and provide **Load 1 / Load 2 / Unload 1 / Unload 2** buttons that send `/goal_pose` goals to Nav2.
- Verified `colcon build --packages-select linekart` passed; `gz sdf -k src/linekart/worlds/factory.sdf` parsed the SDF (with the expected standalone `model://` URI lookup notice outside Gazebo Sim). Live Gazebo + Nav2 timed rack spawn/despawn and RViz bay goal execution are unverified.

### Navigation & `/scan` QoS fixes

- Updated [the dual-LiDAR merger node](src/linekart/scripts/dual_lidar_merger.py) to publish `/scan` with `RELIABLE` QoS (`QoSProfile(depth=10)`) capped at `20 Hz` (`min_publish_interval_sec: 0.05`) so both `RELIABLE` and `BEST_EFFORT` subscribers receive scans without flooding `slam_toolbox`'s MessageFilter, and added unlatch hysteresis (`lift_down_threshold: 0.02 m`, `unlatch_debounce_sec: 0.6 s`) so brief joint dips under load do not drop the 4-leg mask mid-drive.
- Tuned [Nav2/SLAM parameters](src/linekart/config/nav2_params.yaml): set `NavfnPlanner` `use_astar: false` and `tolerance: 0.50`, and set `inflation_radius` to `0.80 m` (`cost_scaling_factor: 4.5`, above the `0.73 m` chassis inscribed radius) on both costmaps to prevent `Path extraction exhausted` while keeping paths clear of obstacle corners.
- Verified `colcon build --packages-select linekart` and unit-tested `RELIABLE` `/scan` QoS + `0.035 m` dip hold / `0.0 m` unlatch. Live Gazebo load-to-unload navigation is unverified.

### Dynamic planner, local trajectory controller, and recovery behaviors

- Switched [Nav2/SLAM parameters](src/linekart/config/nav2_params.yaml) from `NavfnPlanner` + `RegulatedPurePursuitController` to `nav2_smac_planner::SmacPlanner2D` (`tolerance: 1.0`) + `dwb_core::DWBLocalPlanner` (dynamic trajectory sampling around obstacles instead of stopping on lookahead collisions), set `inflation_radius: 1.15 m` (above the `1.06 m` rack inscribed radius), and added `obstacle_layer` (`/scan`, `6.5 m` range) to `global_costmap` so the global planner sees live dynamic obstacles immediately. Updated `leg_mask_radius` to `0.38 m` in [the dual-LiDAR merger node](src/linekart/scripts/dual_lidar_merger.py).
- Added `behavior_server` (`nav2_behaviors`) to [the Nav2/SLAM launch](src/linekart/launch/nav2_slam.launch.py) and switched `bt_navigator` to `navigate_to_pose_w_replanning_and_recovery.xml` (`spin`, `backup`, `drive_on_heading`, `wait` recoveries). Updated [package.xml](src/linekart/package.xml) dependencies.
- Verified `colcon build --packages-select linekart`, YAML parsing of `nav2_params.yaml`, and presence of `navigate_to_pose_w_replanning_and_recovery.xml`. Live Gazebo dynamic obstacle avoidance and recovery are unverified.

### Clean Gazebo GUI tracking the robot

- Added [gazebo_gui.config](src/linekart/config/gazebo_gui.config) without `EntityTree`/`ComponentInspector` side panels and with `<camera_follow><target>lifter</target>` in `MinimalScene`.
- Updated [gazebo.launch.py](src/linekart/launch/gazebo.launch.py#L57-L62) to pass `--gui-config` when running with the Gazebo GUI (`headless:=false`).
- Verified `colcon build --packages-select linekart` and XML well-formedness of `gazebo_gui.config`. Live Gazebo GUI tracking is unverified.

### Dock station & autonomous factory demo

- Added `dock_station` at world `(-7, 0)` (`map (0.0, -2.7)`) in [factory.sdf](src/linekart/worlds/factory.sdf#L104-L129) and added a green `Dock` marker + **Dock** button in [lift_panel.cpp](src/linekart/src/lift_panel.cpp).
- Updated [factory_stations.cpp](src/linekart/src/factory_stations.cpp) to alternate loading bays (`load_2` after `load_1`, then `load_1`, etc.) `10 s` after the previous rack disappears.
- Added [factory_demo.py](src/linekart/scripts/factory_demo.py) (installed via [CMakeLists.txt](src/linekart/CMakeLists.txt) and `nav2_msgs` in [package.xml](src/linekart/package.xml)) to autonomously execute `Load 1` (lift) → `Unload 1` (drop + precision undock `-2.5 m` & rotate `180°`) → `Load 2` (approach outside legs + TF precision-dock → lift + reverse `-3.5 m` to open aisle & rotate `0°` east) → `Unload 2` (precision-dock → drop + precision undock `-2.5 m` & rotate `180°`) → `Dock`. Tightened `general_goal_checker` (`0.15 m`, `0.08 rad`) in [nav2_params.yaml](src/linekart/config/nav2_params.yaml) and widened `InsideBay` (`0.85 × 0.60 m`) in [factory_stations.cpp](src/linekart/src/factory_stations.cpp). Run with `ros2 run linekart factory_demo.py` after launching `factory.launch.py navigation:=true`.
- Tuned `DWBLocalPlanner` (`max_vel_x: 0.90`, `max_vel_theta: 0.80`, `min_speed_xy: 0.10`, `min_speed_theta: 0.22`, `xy_goal_tolerance: 0.20`, `BaseObstacle.scale: 0.45`), `planner_server` (`expected_planner_frequency: 1.0`), `velocity_smoother` (`[0.90, 0.0, 0.80]`), `general_goal_checker` (`0.20 m`, `0.15 rad`), and `progress_checker.movement_time_allowance: 25.0 s` in [nav2_params.yaml](src/linekart/config/nav2_params.yaml), and increased `factory_demo.py` docking speed (`0.55 m/s`, `0.65 rad/s`).
- Replaced the fixed `rack.dae` visual in [factory_rack_empty](src/linekart/models/factory_rack_empty/model.sdf) (inherited by `factory_rack_loaded`) with a procedural deck/rail rack and 4 prismatic retractable corner legs (`leg_fl_joint`..`leg_rr_joint`, `<gravity>false</gravity>`). [factory_stations.cpp](src/linekart/src/factory_stations.cpp#L80-L98) holds the legs retracted (`0.36 m`, above the `0.13 m` LiDAR plane) every physics step when `rack.z > 0.21 m` and extended (`0.0 m`) on the floor.
- Enabled symmetric bidirectional driving (`±0.90 m/s`) in [nav2_params.yaml](src/linekart/config/nav2_params.yaml) (`min_vel_x: -0.90`, `velocity_smoother.min_velocity: [-0.90, 0.0, -0.80]`, `yaw_goal_tolerance: 3.15`, and DWB critics `[Oscillation, BaseObstacle, GoalAlign, PathAlign, PathDist, GoalDist]`) and in `factory_demo.py` (`dock_to_center` always picks the closer forward/reverse heading without unnecessary 180° spins).
- Removed the 6 static aisle/wall obstacles from [factory.sdf](src/linekart/worlds/factory.sdf) per user request (keeping `dock_station`, `load_1`, `load_2`, `unload_1`, `unload_2`, and `factory_rack_empty`).
- Verified `colcon build --packages-select linekart`, `gz sdf -k src/linekart/models/factory_rack_empty/model.sdf`, `nav2_params.yaml` YAML syntax, and `factory_demo.py` import/bay definitions. Live full-cycle Gazebo demo execution is unverified.

### SolidCraft MCP configuration

- Added `solidcraft-live` to [.mcp.json](.mcp.json) using `/home/hitesh/Documents/ROBO/solidcraft-0.66.0-linux-x86_64.AppImage mcp --connect 127.0.0.1:27878` alongside the existing `robotcad` entry.
- Verified `solidcraft-live` MCP access via `inspect_design`, which returned the live `room_model_v1` design (`/home/hitesh/Documents/ROBO/solidcraft/room_model_v1.sc`, 9 bodies). `.mcp.json` reload in external MCP clients is unverified.

### Room world model from SolidCraft

- Exited Assemble Mode in SolidCraft (`assemble.finish`), verified zero body interferences (`inspect.interference`), and exported `room_model_v1` meshes from SolidCraft.
- Created 9 separate static SDF models under `src/linekart/models/` (`ground`, `wall`, `fridge`, `bedroom1_table`, `bedroom1_bed`, `bedroom2_bed`, `kitchen_top`, `hall_cupboard`, `kitchen_cupboard`), each with its own `model.config`, `model.sdf`, and `meshes/<name>.stl`.
- Added [room.sdf](src/linekart/worlds/room.sdf) including all 9 separate models and [room.launch.py](src/linekart/launch/room.launch.py) spawning `lifter` in the open hall (`(-2.0, 0.6, 0.012)`). Run with `ros2 launch linekart room.launch.py` (supports `headless:=true`, `use_rviz:=true`, `navigation:=true`).
- Verified `colcon build --packages-select linekart`, `gz sdf -k` on all 9 `model.sdf` files (`Valid.`), and `ros2 launch linekart room.launch.py --show-args`. `gz sdf -k src/linekart/worlds/room.sdf` showed the expected standalone `model://` URI lookup notice outside Gazebo Sim. Live Gazebo launch in the room world is unverified.

### `robo_bot` package from SolidCraft (`linekart` removed)

- Assembled `robo` in SolidCraft: grouped bodies into grounded `base_link`, `left_wheel`, `front_caster`, `lidar_link`, `camera_link`, and `ir_link`, mirrored `left_wheel` across `XZ` (`left_wheel:2`) and `front_caster` across `YZ` (`front_caster:2`), added `revolute` wheel joints (`left_wheel_joint`, `right_wheel_joint`) and `rigid` sensor/caster joints (`inspect.interference` passed with `count: 0`, 11 bodies).
- Exported URDF and 6 STL meshes from SolidCraft (`file.export` `format: "urdf"`).
- Removed `src/linekart` (plus `build/linekart` and `install/linekart`) and created the new ROS 2 package [src/robo_bot](src/robo_bot) with [robo.urdf.xacro](src/robo_bot/urdf/robo.urdf.xacro) (including Gazebo `DiffDrive`, `JointStatePublisher`, and zero-friction casters), [display.launch.py](src/robo_bot/launch/display.launch.py), [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py), [empty.sdf](src/robo_bot/worlds/empty.sdf), and [robo.rviz](src/robo_bot/rviz/robo.rviz).
- Run with:
  - RViz: `ros2 launch robo_bot display.launch.py`
  - Gazebo: `ros2 launch robo_bot gazebo.launch.py` (supports `headless:=true`)
- Verified `colcon build --packages-select robo_bot`, `/opt/ros/lyrical/bin/xacro src/robo_bot/urdf/robo.urdf.xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`), `gz sdf -k src/robo_bot/worlds/empty.sdf` (`Valid.`), and `--show-args` on both launch files. Live Gazebo/RViz GUI execution is unverified.

### Workspace and repository renamed to `robo_ws`

- Renamed the GitHub repository `hitesh7424/linekart_ws` to `hitesh7424/robo_ws`, updated `origin` to `https://github.com/hitesh7424/robo_ws.git`, and moved the local workspace directory from `/home/hitesh/linekart_ws` to `/home/hitesh/robo_ws`.
- Rebuilt `robo_bot` cleanly in `/home/hitesh/robo_ws`. Live Gazebo/RViz GUI execution is unverified.

### Separated `ir_mount_link` attachment in SolidCraft & `robo_bot`

- Moved `ir_sensor_mount` out of `base_link` into its own `ir_mount_link` component in SolidCraft with a rigid `ir_mount_joint` to `base_link`, leaving `chassis` and the prismatic `top_plate` (`0–0.045 m`) separate.
- Re-exported URDF (`12` links, `11` joints) and STLs (`robo_urdf-chassis.stl`, `robo_urdf-top_plate.stl`, `robo_urdf-ir_mount_link.stl`, etc.) to `/home/hitesh/Documents/ROBO/solidcraft/robo_urdf*`.
- Updated [robo.urdf.xacro](src/robo_bot/urdf/robo.urdf.xacro) with `chassis`, `top_plate_2` (prismatic + `JointPositionController`), and `ir_mount_link`.
- Copied the updated `robo_urdf-*.stl` meshes into [src/robo_bot/meshes](src/robo_bot/meshes) and verified `colcon build --packages-select robo_bot` and `/opt/ros/lyrical/bin/xacro src/robo_bot/urdf/robo.urdf.xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`). Live Gazebo/RViz GUI execution and `/top_plate/position` prismatic actuation are unverified.

### Separated `ir_sensor_link` and `ir_light_link` in SolidCraft & `robo_bot`

- Renamed `ir_link` / `ir_joint` in SolidCraft (`robo`) to `ir_sensor_link` / `ir_sensor_joint`, created `ir_light_link`, moved `ir_light` out of `ir_sensor_link` into `ir_light_link`, and added a rigid `ir_light_joint` to `base_link` (`dof: 0`, zero errors/conflicts), then saved `/home/hitesh/Documents/ROBO/solidcraft/robo.sc`.
- Re-exported URDF (`13` links, `12` joints) and STLs (`robo_urdf-ir_sensor_link.stl`, `robo_urdf-ir_light_link.stl`, etc.) to `/home/hitesh/Documents/ROBO/solidcraft/robo_urdf*`.
- Replaced `ir_link` / `ir_joint` with `ir_sensor_link` (`ir_sensor_joint`) and `ir_light_link` (`ir_light_joint`) in [robo.urdf.xacro](src/robo_bot/urdf/robo.urdf.xacro), copied `robo_urdf-ir_sensor_link.stl` and `robo_urdf-ir_light_link.stl` into [src/robo_bot/meshes](src/robo_bot/meshes), and removed `src/robo_bot/meshes/robo_urdf-ir_link.stl`.
- Verified `colcon build --packages-select robo_bot` and `/opt/ros/lyrical/bin/xacro src/robo_bot/urdf/robo.urdf.xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`). Live Gazebo/RViz GUI execution and Gazebo sensor/light plugins for `ir_sensor_link` / `ir_light_link` are unverified / not yet added.

### Added SolidCraft `room_model_v1` world to `robo_bot`

- Copied `/home/hitesh/Documents/ROBO/solidcraft/room_model_v1_sdf` into [src/robo_bot/models/room_model_v1](src/robo_bot/models/room_model_v1) (`model.config`, `model.sdf`, and the 9 STL meshes: `ground`, `wall`, `fridge`, `bedroom1_table`, `bedroom1_bed`, `bedroom2_bed`, `kitchen_top`, `hall_cupboard`, `kitchen_cupboard`), updated its mesh URIs to `model://room_model_v1/meshes/...`, and updated [CMakeLists.txt](src/robo_bot/CMakeLists.txt) to install `models`.
- Added [room.sdf](src/robo_bot/worlds/room.sdf) including `model://room_model_v1`, updated [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) to add `robo_bot/models` to `GZ_SIM_RESOURCE_PATH` and `SDF_PATH`, and added [room.launch.py](src/robo_bot/launch/room.launch.py) spawning `robo` in the open hall at `(-2.0, 0.6, 0.042)`.
- Run with: `ros2 launch robo_bot room.launch.py` (supports `headless:=true`).
- Verified `colcon build --packages-select robo_bot` (`1 package finished`), `gz sdf -k install/robo_bot/share/robo_bot/models/room_model_v1/model.sdf` (`Valid.`), and `ros2 launch robo_bot room.launch.py --show-args`. `gz sdf -k install/robo_bot/share/robo_bot/worlds/room.sdf` showed the expected standalone `model://room_model_v1` lookup notice outside Gazebo Sim. Live Gazebo execution in `room.sdf` is unverified.

### Fixed `robo` joint alignment and part colors in SolidCraft & `robo_bot`

- Shifted `Rigid Joint1` (`chassis_fixed`) by `+50 mm` in world `+X` (`xyz="0.125 0 0.01"`) so `chassis` (`[-125, +125] mm`), its axle/wheel cutouts, caster sockets, and `lidar` pad align with `left_wheel:1`, `left_wheel:2`, `front_caster:1`, `front_caster:2`, and `lidar_link:1`, and shifted `camera_joint`, `ir_mount_joint`, `ir_sensor_joint`, and `ir_light_joint` by `+50 mm` in `+X` (`xyz="0.05 0 0"`) so the front sensor assembly stays flush on `chassis`.
- Assigned distinct part appearances in SolidCraft (`robo.sc`) and matching URDF materials in [robo.urdf.xacro](src/robo_bot/urdf/robo.urdf.xacro): `chassis_charcoal`, `top_plate_silver`, `wheel_black`, `caster_steel`, `lidar_blue`, `camera_black`, `mount_orange`, `ir_sensor_green`, and `ir_light_red`.
- Saved `/home/hitesh/Documents/ROBO/solidcraft/robo.sc`, re-exported URDF/STLs, copied STLs into [src/robo_bot/meshes](src/robo_bot/meshes), rebuilt with `colcon build --packages-select robo_bot`, and verified `/opt/ros/lyrical/bin/xacro src/robo_bot/urdf/robo.urdf.xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`). SolidCraft `bottom` and `iso` renders confirmed wheel, caster, and front-mount alignment; live Gazebo visual inspection after the update is unverified.

### Rebuilt SolidCraft assembly & modularized `robo_bot` xacros

- Reverted `robo.sc` to its original parametric design (deleting the old `BodyTransfer`/`CapturePosition` features and empty components) and created a fresh SolidCraft assembly with every body in its own link component at its true CAD pose: `base_link` (grounded), `chassis_link`, `left_wheel_link` (mirrored `left_wheel_link:2`), `front_caster_link` (mirrored `front_caster_link:2`), `top_plate_link` (prismatic `0–0.045 m`), `lidar_link`, `camera_link`, `ir_mount_link`, `ir_sensor_link`, and `ir_light_link` (zero joint errors/conflicts, zero body displacement).
- Saved `/home/hitesh/Documents/ROBO/solidcraft/robo.sc` and exported `robo_urdf` + the 9 STL meshes (`robo_urdf-chassis_link.stl`, `robo_urdf-left_wheel_link.stl`, `robo_urdf-front_caster_link.stl`, `robo_urdf-top_plate_link.stl`, `robo_urdf-lidar_link.stl`, `robo_urdf-camera_link.stl`, `robo_urdf-ir_mount_link.stl`, `robo_urdf-ir_sensor_link.stl`, `robo_urdf-ir_light_link.stl`).
- Deleted the old robot URDF/meshes in `src/robo_bot` and replaced them with 5 modular xacro files:
  - [drive_base.xacro](src/robo_bot/urdf/drive_base.xacro): `base_link`, `chassis_link`, `left_wheel_link`, `right_wheel_link`, `front_caster_link`, `rear_caster_link`, zero-friction casters, and Gazebo `DiffDrive`.
  - [ir_module.xacro](src/robo_bot/urdf/ir_module.xacro): `ir_mount_link`, `ir_sensor_link`, and `ir_light_link`.
  - [top_plate.xacro](src/robo_bot/urdf/top_plate.xacro): `top_plate_link` (`top_plate_joint`, prismatic `0–0.045 m`) + `JointPositionController` on `/top_plate/position`.
  - [sensors.xacro](src/robo_bot/urdf/sensors.xacro): `lidar_link`, `camera_link`, and `<xacro:include>` of `ir_module.xacro`.
  - [robo.urdf.xacro](src/robo_bot/urdf/robo.urdf.xacro): top-level robot xacro assembling `drive_base`, `top_plate`, `sensors`, and `JointStatePublisher`.
- Verified clean `colcon build --packages-select robo_bot` and `/opt/ros/lyrical/bin/xacro src/robo_bot/urdf/robo.urdf.xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`). Live Gazebo/RViz GUI execution with the modular xacros is unverified.

### Added Gazebo sensors, IR light, and drive/bridge config for `robo_bot`

- Updated [drive_base.xacro](src/robo_bot/urdf/drive_base.xacro) with drive wheel friction (`mu1=1.0`, `mu2=1.0` on `left_wheel_link` and `right_wheel_link`) and `DiffDrive` acceleration/odometry tuning (`odom_publish_frequency=30`, `max_linear_acceleration=1.0`, `max_angular_acceleration=2.0`).
- Added Gazebo `gpu_lidar` (`/scan`, `360` samples, `0.12–12.0 m`) on `lidar_link` and `camera` (`/camera/image_raw`, `/camera/camera_info`, `640×480`) on `camera_link` in [sensors.xacro](src/robo_bot/urdf/sensors.xacro).
- Added downward-facing Gazebo `gpu_lidar` (`/ir_sensor/scan`, `5` samples, `0.005–0.5 m`) on `ir_sensor_link` and a downward `spot` light (`ir_spot_light`) on `ir_light_link` in [ir_module.xacro](src/robo_bot/urdf/ir_module.xacro).
- Updated `ros_gz_bridge` in [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) to bridge `/scan`, `/ir_sensor/scan`, `/camera/image_raw`, `/camera/camera_info`, and `/top_plate/position` alongside `/clock`, `/cmd_vel`, `/odom`, `/tf`, and `/joint_states`.
- Verified `colcon build --packages-select robo_bot`, `xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`), and a headless `ros2 launch robo_bot room.launch.py headless:=true` run: `/scan` (`360` ranges), `/ir_sensor/scan` (`5` ranges, `0.0277 m`), `/camera/image_raw` (`640×480`), `/camera/camera_info` (`640×480`), and driving `1.4412 m` via `/cmd_vel` on `/odom` all succeeded. Live Gazebo GUI and `/top_plate/position` actuation remain unverified.

### Configured YDLIDAR X2 & Waveshare 32695 AR0144 stereo camera in `robo_bot`

- Updated [sensors.xacro](src/robo_bot/urdf/sensors.xacro):
  - Configured `ydlidar_x2` (`gpu_lidar` on `lidar_link`) to `360°`, `0.10–8.0 m` range, `360` samples, `7 Hz` on `/scan`.
  - Added `camera_left_link` (`y = +0.026 m`) and `camera_right_link` (`y = -0.026 m`) with a `52 mm` baseline on `camera_link` and synchronized `ar0144_left` / `ar0144_right` `camera` sensors (`1280×800` per eye, `30 Hz`, `90°` FOV, zero distortion `k1=k2=k3=p1=p2=0`) on `/camera/left/*` and `/camera/right/*`.
- Updated `ros_gz_bridge` in [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) to bridge `/camera/left/image_raw`, `/camera/left/camera_info`, `/camera/right/image_raw`, and `/camera/right/camera_info`.
- Verified `colcon build --packages-select robo_bot`, `xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`), and headless `ros2 launch robo_bot room.launch.py headless:=true` (`/scan`: `360` samples, `0.1–8.0 m`; `/camera/left/*` and `/camera/right/*`: `1280×800`, `D = [0, 0, 0, 0, 0]`). Live stereo disparity/RViz image viewing remains unverified.

### Organized individual sensors under `urdf/sensors/`

- Split individual sensor definitions into [src/robo_bot/urdf/sensors](src/robo_bot/urdf/sensors):
  - [ydlidar_x2.xacro](src/robo_bot/urdf/sensors/ydlidar_x2.xacro) (`lidar_link` + `ydlidar_x2` `gpu_lidar`)
  - [stereo_camera.xacro](src/robo_bot/urdf/sensors/stereo_camera.xacro) (`camera_link`, `camera_left_link`, `camera_right_link` + `ar0144_left`/`ar0144_right` stereo cameras)
  - [ir_module.xacro](src/robo_bot/urdf/sensors/ir_module.xacro) (moved from `urdf/ir_module.xacro`: `ir_mount_link`, `ir_sensor_link`, `ir_light_link`, `ir_sensor` `gpu_lidar`, and `ir_spot_light`)
- Updated [sensors.xacro](src/robo_bot/urdf/sensors.xacro) to include and instantiate all three from `urdf/sensors/`.
- Verified clean `colcon build --packages-select robo_bot` and `/opt/ros/lyrical/bin/xacro src/robo_bot/urdf/robo.urdf.xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`).

### Added multi-robot `robot_namespace` support to `robo_bot`

- Added `robot_namespace` (default `""`) to [robo.urdf.xacro](src/robo_bot/urdf/robo.urdf.xacro), propagating `ns_prefix` and `tf_prefix` to [drive_base.xacro](src/robo_bot/urdf/drive_base.xacro), [top_plate.xacro](src/robo_bot/urdf/top_plate.xacro), [sensors.xacro](src/robo_bot/urdf/sensors.xacro), [ydlidar_x2.xacro](src/robo_bot/urdf/sensors/ydlidar_x2.xacro), [stereo_camera.xacro](src/robo_bot/urdf/sensors/stereo_camera.xacro), and [ir_module.xacro](src/robo_bot/urdf/sensors/ir_module.xacro) so all Gazebo topics (`/cmd_vel`, `/odom`, `/tf`, `/joint_states`, `/top_plate/position`, `/scan`, `/ir_sensor/scan`, `/camera/left/*`, `/camera/right/*`) and TF frames (`odom`, `base_link`, sensor frames) are cleanly prefixed when `robot_namespace` is set.
- Updated [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) and [room.launch.py](src/robo_bot/launch/room.launch.py) with `robot_namespace` and `start_gazebo` (`true`/`false`), namespacing `robot_state_publisher` (`frame_prefix`), entity name, and `ros_gz_bridge` topics (keeping `/clock` global when `start_gazebo:=true`).
- Example multi-robot launch:
  - Robot 1: `ros2 launch robo_bot room.launch.py robot_namespace:=robo1 spawn_x:=-2.0 spawn_y:=0.6`
  - Robot 2: `ros2 launch robo_bot room.launch.py start_gazebo:=false robot_namespace:=robo2 spawn_x:=-1.0 spawn_y:=0.6`
- Verified `colcon build --packages-select robo_bot` (`1 package finished [0.51s]`) and `xacro` -> `gz sdf -p` for both default (`""`) and `robot_namespace:=robo1`. Live multi-robot Gazebo spawning is unverified.

### Added Teach Pendant GUI controller (`teach_pendant.py`)

- Added [teach_pendant.py](src/robo_bot/scripts/teach_pendant.py) (installed via [CMakeLists.txt](src/robo_bot/CMakeLists.txt) and [package.xml](src/robo_bot/package.xml)) providing a `tkinter` + `rclpy` teach pendant:
  - Live namespace switcher (`robot_namespace` parameter or GUI `NS` input) for single or multi-robot operation.
  - **Emergency Stop (Space)**, hold-to-jog 8-way drive pad + `WASD`/arrow keys, linear (`0.05–0.80 m/s`) and angular (`0.20–2.00 rad/s`) speed sliders.
  - Top-plate lift slider (`0.000–0.045 m`) + **Raise**/**Lower** buttons on `/top_plate/position`.
  - Live telemetry readout (`/odom` pose & velocity, `/scan` min distance, `/ir_sensor/scan` floor distance, `/joint_states` `top_plate_joint`) and **Teach Pose** / **Go To Selected** waypoint playback.
- Run with:
  - Default robot: `ros2 run robo_bot teach_pendant.py`
  - Namespaced robot: `ros2 run robo_bot teach_pendant.py --ros-args -p robot_namespace:=robo1`
- Verified `colcon build --packages-select robo_bot` (`1 package finished [0.85s]`), `ros2 pkg executables robo_bot` (`robo_bot teach_pendant.py`), `python3 -m py_compile`, and `tkinter`/`rclpy` imports. Live GUI interaction against Gazebo is unverified.

### Added `base_footprint` link

- Added `base_footprint` as the root link in [drive_base.xacro](src/robo_bot/urdf/drive_base.xacro) with `base_joint` (`base_footprint` -> `base_link`, `xyz="0 0 0.030"`) and updated `DiffDrive` `<child_frame_id>` to `${tf_prefix}base_footprint`.
- Updated default `spawn_z` to `0.002` in [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) and `0.012` in [room.launch.py](src/robo_bot/launch/room.launch.py) to account for the `0.030 m` footprint-to-`base_link` offset.
- Verified `colcon build --packages-select robo_bot` (`1 package finished`) and `/opt/ros/lyrical/bin/xacro src/robo_bot/urdf/robo.urdf.xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`). Live Gazebo spawning with `base_footprint` is unverified.

### Added `bringup.launch.py` and Gazebo camera-follow GUI config

- Added [gazebo_gui.config](src/robo_bot/config/gazebo_gui.config) (installed via [CMakeLists.txt](src/robo_bot/CMakeLists.txt)) with `<camera_follow><target>robo</target>` in `MinimalScene` and wired it into [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) via `--gui-config` when `headless:=false`.
- Added [bringup.launch.py](src/robo_bot/launch/bringup.launch.py) with `sim:=false`, `rviz:=false`, `teach_pendant:=false`, `state_publisher_gui:=false`, `world:=room.sdf`, `spawn_x:=-1.5`, `spawn_y:=0.4`, `spawn_z:=0.012`, `robot_namespace:=''`, `headless:=false`, and `start_gazebo:=true`.
- Run with: `ros2 launch robo_bot bringup.launch.py sim:=true teach_pendant:=true` (optionally add `rviz:=true`, `state_publisher_gui:=true`).
- Verified `colcon build --packages-select robo_bot` (`1 package finished [0.80s]`) and `ros2 launch robo_bot bringup.launch.py --show-args`, and launched `bringup.launch.py sim:=true teach_pendant:=true` in the background. Live GUI camera-follow and RViz interaction remain unverified.

### Decorated `room_model_v1` and `room.sdf`

- Updated [model.sdf](src/robo_bot/models/room_model_v1/model.sdf) with distinct per-part colors and finishes (warm oak floor, cream plaster walls, brushed stainless fridge, walnut table, slate-blue/sage beds, granite kitchen top, teak/espresso cupboards).
- Decorated [room.sdf](src/robo_bot/worlds/room.sdf) with warm indoor ceiling lights (`hall_ceiling_light`, `kitchen_ceiling_light`, `bedroom1_light`, `bedroom2_light`), hall woven rug (`hall_rug`), `hall_sofa` with cushions, `hall_plant`, `wall_art_1`, `bedroom1_decor` (pillows, rug, lamp) & `desk_chair`, `bedroom2_decor` (pillows, nightstand, lamp), and `kitchen_decor` (stove pad, pot, fruit bowl, barstools).
- Verified `colcon build --packages-select robo_bot` and `gz sdf -k install/robo_bot/share/robo_bot/models/room_model_v1/model.sdf` (`Valid.`); `gz sdf -k install/robo_bot/share/robo_bot/worlds/room.sdf` showed only the expected standalone `model://room_model_v1` lookup notice outside Gazebo Sim. Relaunched `bringup.launch.py sim:=true teach_pendant:=true`.
- Reduced `wall.stl` height in [model.sdf](src/robo_bot/models/room_model_v1/model.sdf) via `<scale>1 1 0.16</scale>` (`0.40 m`, ~`2.5×` robot height) and lowered `wall_art_1` in [room.sdf](src/robo_bot/worlds/room.sdf) to `z = 0.24 m`; added `<camera_clip><near>0.75</near><far>200</far></camera_clip>` and elevated `<camera_follow>` offset (`-1.1 -0.6 0.95`) in [gazebo_gui.config](src/robo_bot/config/gazebo_gui.config) so walls near the camera clip out of view. Verified `colcon build --packages-select robo_bot` and `gz sdf -k model.sdf` (`Valid.`), and relaunched `bringup.launch.py sim:=true teach_pendant:=true`.

### Modularized `top_plate` into `actuator` module

- Moved `top_plate.xacro` into [src/robo_bot/urdf/actuators/top_plate.xacro](src/robo_bot/urdf/actuators/top_plate.xacro) and added [actuator.xacro](src/robo_bot/urdf/actuator.xacro) (`<xacro:actuator>` macro) so future actuators (such as a robotic arm) can be swapped in one place.
- Updated [robo.urdf.xacro](src/robo_bot/urdf/robo.urdf.xacro) to include `actuator.xacro` and instantiate `<xacro:actuator parent="chassis_link" ns_prefix="${ns_prefix}" tf_prefix="${tf_prefix}"/>`.
- Verified clean `colcon build --packages-select robo_bot` (`1 package finished`) and `/opt/ros/lyrical/bin/xacro` -> `gz sdf -p` for both default and `robot_namespace:=robo1`.

### Added stereo depth node (`stereo_depth.py`)

- Added [stereo_depth.py](src/robo_bot/scripts/stereo_depth.py) (installed via [CMakeLists.txt](src/robo_bot/CMakeLists.txt)) using OpenCV `StereoSGBM` + `cv_bridge` + `message_filters.ApproximateTimeSynchronizer` on `${ns_prefix}/camera/{left,right}/image_raw` and `${ns_prefix}/camera/left/camera_info` (`baseline=0.052 m`), publishing:
  - `${ns_prefix}/camera/depth/image_raw` (`32FC1`, metric depth in meters)
  - `${ns_prefix}/camera/depth/camera_info`
  - `${ns_prefix}/camera/depth/image_vis` (`rgb8` Turbo colormap preview when subscribed)
- Wired `stereo_depth.py` into [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) (`stereo_depth:=true` default).
- Verified `colcon build --packages-select robo_bot` (`1 package finished [1.11s]`), `ros2 pkg executables robo_bot` (`robo_bot stereo_depth.py`), and headless `bringup.launch.py sim:=true headless:=true` (`/camera/depth/image_raw`: `32FC1`, `1280×800`, `475,412` valid pixels, `0.531–4.841 m`, median `1.664 m`). Live RViz depth visualization remains unverified.

### Organized individual & combined launch files

- Individual launches:
  - [display.launch.py](src/robo_bot/launch/display.launch.py): handles `rviz`, `state_publisher_gui`, `start_rsp`, and `robot_namespace`.
  - [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py): handles Gazebo (`headless`, `world`, `spawn_x/y/z`), `stereo_depth`, `teach_pendant`, and `robot_namespace`.
  - [web_control.launch.py](src/robo_bot/launch/web_control.launch.py): handles `web_control.py` + `rosbridge_websocket` (`port`, `robot_namespace`).
- Combined launch:
  - [bringup.launch.py](src/robo_bot/launch/bringup.launch.py): composes `sim` (`headless`, `stereo_depth`, `world`, `spawn_x/y/z`), `rviz`, `state_publisher_gui`, `teach_pendant`, `web_control` (`port`), and `robot_namespace` (all mode flags default `false`, `world` defaults to `room.sdf`).
- Verified `colcon build --packages-select robo_bot` (`1 package finished`) and `--show-args` on `display.launch.py`, `gazebo.launch.py`, `web_control.launch.py`, and `bringup.launch.py`. Removed the redundant `room.launch.py` (use `bringup.launch.py sim:=true` for `room.sdf`).

### Fixed `top_plate` full-stroke wobble & switched IR sensor to downward line-following camera

- Updated [top_plate.xacro](src/robo_bot/urdf/actuators/top_plate.xacro): replaced the 50k-triangle STL collision with a clean tray cylinder (`radius=0.10`, `length=0.025`), added `<dynamics damping="1.5" friction="0.0"/>`, and tuned `JointPositionController` (`p_gain=800.0`, `i_gain=400.0`, `d_gain=50.0`, `i_max=10.0`) so `top_plate_joint` reaches full extension without chatter or wobble.
- Updated [ir_module.xacro](src/robo_bot/urdf/sensors/ir_module.xacro): switched `ir_sensor` from `gpu_lidar` to a downward-facing line-following `camera` (`64×32`, `90°` FOV, `30 Hz`) on `${ns_prefix}/ir_sensor/image_raw` and `${ns_prefix}/ir_sensor/camera_info`, and widened `ir_spot_light` (`inner_angle=1.2`, `outer_angle=1.8`, `range=0.6`, `cast_shadows=false`) to cover the full IR sensor field of view.
- Updated [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) `ros_gz_bridge` and [teach_pendant.py](src/robo_bot/scripts/teach_pendant.py) for `/ir_sensor/image_raw`.
- Verified `colcon build --packages-select robo_bot` (`1 package finished [0.61s]`), `xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`), and headless `bringup.launch.py sim:=true headless:=true stereo_depth:=false`: `/top_plate/position` `0.045` reached `0.04476 m` (`0.00001 m` tail spread, zero wobble) and `/ir_sensor/image_raw` published `rgb8 64×32`. Live GUI line-following visual check remains unverified.

### Replaced wheel/caster STL collisions with cylinders and spheres

- Updated [drive_base.xacro](src/robo_bot/urdf/drive_base.xacro): replaced `left_wheel_link` and `right_wheel_link` STL collisions with `<cylinder radius="0.033" length="0.025"/>`, and replaced `front_caster_link` and `rear_caster_link` STL collisions with `<sphere radius="0.011"/>` at `xyz="0.1035 0 -0.019"` (flush at `z = -0.030 m` with the drive wheels to eliminate forward/backward rocking).
- Verified `colcon build --packages-select robo_bot` (`1 package finished [0.58s]`), `xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`), and headless `bringup.launch.py sim:=true headless:=true stereo_depth:=false` forward/reverse driving (`0.0 -> 0.5184 -> -0.1188 m`). Live GUI visual check remains unverified.

### Fixed `stereo_depth.py` `rgb8` publishing & RViz `Target Frame`

- Fixed `KeyError: 16` in [stereo_depth.py](src/robo_bot/scripts/stereo_depth.py) when publishing `/camera/depth/image_vis` (`rgb8`) by populating `sensor_msgs/msg/Image` directly from `vis_rgb.tobytes()` instead of `cv_bridge.cv2_to_imgmsg(..., 'rgb8')`.
- Updated [robo.rviz](src/robo_bot/rviz/robo.rviz): changed `Orbit` view `Target Frame` from `base_link` to `<Fixed Frame>` (`odom`) so LiDAR scan points stay fixed in the world while the robot rotates, and added an enabled `Stereo Depth` `Image` display subscribed to `/camera/depth/image_vis`.
- Verified `colcon build --packages-select robo_bot` (`1 package finished`) and `py_compile`, and relaunched `bringup.launch.py sim:=true rviz:=true teach_pendant:=true`. Live RViz depth image and stationary-scan rotation remain to be visually confirmed in the GUI.

### Added 9-DOF IMU (gyro, accelerometer, magnetometer) from SolidCraft

- Grouped `imu` in SolidCraft (`robo.sc`) into `imu_link` with rigid `imu_joint` to `chassis_link`, saved `robo.sc`, and exported/copied `robo_urdf-imu_link.stl` into [src/robo_bot/meshes](src/robo_bot/meshes).
- Created [imu.xacro](src/robo_bot/urdf/sensors/imu.xacro) with Gazebo `imu` (`100 Hz`, `${ns_prefix}/imu/data`) and `magnetometer` (`50 Hz`, `${ns_prefix}/imu/mag`) sensors, and wired `<xacro:imu>` into [sensors.xacro](src/robo_bot/urdf/sensors.xacro).
- Added `gz-sim-imu-system`, `gz-sim-magnetometer-system`, and `<magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>` to [room.sdf](src/robo_bot/worlds/room.sdf) and [empty.sdf](src/robo_bot/worlds/empty.sdf), and bridged `${ns_prefix}/imu/data` and `${ns_prefix}/imu/mag` in [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py).
- Verified `colcon build --packages-select robo_bot` (`1 package finished [0.68s]`), `xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`), and headless `bringup.launch.py sim:=true headless:=true stereo_depth:=false`: `/imu/data` (`linear_acceleration.z = 9.808 m/s²`) and `/imu/mag` (`(6.0e-6, 2.3e-5, -4.2e-5) T`).

### Reduced rotational wheel slip / odometry drift

- Updated [drive_base.xacro](src/robo_bot/urdf/drive_base.xacro): narrowed drive wheel collision cylinders to `length="0.006"` (`radius="0.033"`), increased wheel contact grip (`mu1=10.0`, `mu2=10.0`, `kp=1000000.0`, `kd=100.0`), and gave casters `0.2 mm` clearance (`xyz="0.1035 0 -0.0188"`) so full robot weight rests on the drive wheels.
- Verified in headless Gazebo (`bringup.launch.py sim:=true headless:=true stereo_depth:=false`) during a `2.5 s` `0.8 rad/s` rotation: `odom` vs `imu` yaw error dropped from `+15.51°` (`18.7%`) to `-2.61°` (`2.4%`: `odom_dyaw=105.52°`, `imu_dyaw=108.12°`).

### Split `robo_bot` into multi-package structure

- Replaced monolithic `src/robo_bot` with 4 ROS 2 packages:
  - [src/robo_description](src/robo_description): `urdf/` (`robo.urdf.xacro`, `drive_base.xacro`, `actuator.xacro`, `actuators/`, `sensors.xacro`, `sensors/`), `meshes/`, `rviz/robo.rviz`, and `launch/display.launch.py`.
  - [src/robo_gazebo](src/robo_gazebo): `config/gazebo_gui.config`, `models/room_model_v1/`, `worlds/` (`empty.sdf`, `room.sdf`), and `launch/gazebo.launch.py`.
  - [src/robo_control](src/robo_control): `scripts/` (`teach_pendant.py`, `stereo_depth.py`, `web_control.py`) and `launch/web_control.launch.py`.
  - [src/robo_bringup](src/robo_bringup): `launch/bringup.launch.py` composing `robo_description`, `robo_gazebo`, and `robo_control`.
- Updated [commands.md](commands.md), [website/model.js](website/model.js), [website/simulation.js](website/simulation.js), and [website/description.mjs](website/description.mjs) to point to the split package paths.
- Run with:
  - Build: `colcon build --packages-select robo_description robo_gazebo robo_control robo_bringup`
  - Combined bringup: `ros2 launch robo_bringup bringup.launch.py sim:=true rviz:=true teach_pendant:=true web_control:=true`
  - Individual: `ros2 launch robo_description display.launch.py`, `ros2 launch robo_gazebo gazebo.launch.py`, `ros2 launch robo_control web_control.launch.py`
- Verified `colcon build --packages-select robo_description robo_gazebo robo_control robo_bringup` (`4 packages finished [9.16s]`), `xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`), `ros2 pkg executables robo_control`, and `--show-args` on all 4 launch files. Live Gazebo run after the package split is unverified.

### Configured YDLIDAR X2 & Waveshare 32695 AR0144 stereo camera in `robo_bot`

- Updated [sensors.xacro](src/robo_bot/urdf/sensors.xacro):
  - Configured `ydlidar_x2` (`gpu_lidar` on `lidar_link`) to `360°`, `0.10–8.0 m` range, `360` samples, `7 Hz` on `/scan`.
  - Added `camera_left_link` (`y = +0.026 m`) and `camera_right_link` (`y = -0.026 m`) with a `52 mm` baseline on `camera_link` and synchronized `ar0144_left` / `ar0144_right` `camera` sensors (`1280×800` per eye, `30 Hz`, `90°` FOV, zero distortion `k1=k2=k3=p1=p2=0`) on `/camera/left/*` and `/camera/right/*`.
- Updated `ros_gz_bridge` in [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) to bridge `/camera/left/image_raw`, `/camera/left/camera_info`, `/camera/right/image_raw`, and `/camera/right/camera_info`.
- Verified `colcon build --packages-select robo_bot`, `xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`), and headless `ros2 launch robo_bot room.launch.py headless:=true` (`/scan`: `360` samples, `0.1–8.0 m`; `/camera/left/*` and `/camera/right/*`: `1280×800`, `D = [0, 0, 0, 0, 0]`). Live stereo disparity/RViz image viewing remains unverified.

### Organized individual sensors under `urdf/sensors/`

- Split individual sensor definitions into [src/robo_bot/urdf/sensors](src/robo_bot/urdf/sensors):
  - [ydlidar_x2.xacro](src/robo_bot/urdf/sensors/ydlidar_x2.xacro) (`lidar_link` + `ydlidar_x2` `gpu_lidar`)
  - [stereo_camera.xacro](src/robo_bot/urdf/sensors/stereo_camera.xacro) (`camera_link`, `camera_left_link`, `camera_right_link` + `ar0144_left`/`ar0144_right` stereo cameras)
  - [ir_module.xacro](src/robo_bot/urdf/sensors/ir_module.xacro) (moved from `urdf/ir_module.xacro`: `ir_mount_link`, `ir_sensor_link`, `ir_light_link`, `ir_sensor` `gpu_lidar`, and `ir_spot_light`)
- Updated [sensors.xacro](src/robo_bot/urdf/sensors.xacro) to include and instantiate all three from `urdf/sensors/`.
- Verified clean `colcon build --packages-select robo_bot` and `/opt/ros/lyrical/bin/xacro src/robo_bot/urdf/robo.urdf.xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`).

### Added multi-robot `robot_namespace` support to `robo_bot`

- Added `robot_namespace` (default `""`) to [robo.urdf.xacro](src/robo_bot/urdf/robo.urdf.xacro), propagating `ns_prefix` and `tf_prefix` to [drive_base.xacro](src/robo_bot/urdf/drive_base.xacro), [top_plate.xacro](src/robo_bot/urdf/top_plate.xacro), [sensors.xacro](src/robo_bot/urdf/sensors.xacro), [ydlidar_x2.xacro](src/robo_bot/urdf/sensors/ydlidar_x2.xacro), [stereo_camera.xacro](src/robo_bot/urdf/sensors/stereo_camera.xacro), and [ir_module.xacro](src/robo_bot/urdf/sensors/ir_module.xacro) so all Gazebo topics (`/cmd_vel`, `/odom`, `/tf`, `/joint_states`, `/top_plate/position`, `/scan`, `/ir_sensor/scan`, `/camera/left/*`, `/camera/right/*`) and TF frames (`odom`, `base_link`, sensor frames) are cleanly prefixed when `robot_namespace` is set.
- Updated [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) and [room.launch.py](src/robo_bot/launch/room.launch.py) with `robot_namespace` and `start_gazebo` (`true`/`false`), namespacing `robot_state_publisher` (`frame_prefix`), entity name, and `ros_gz_bridge` topics (keeping `/clock` global when `start_gazebo:=true`).
- Example multi-robot launch:
  - Robot 1: `ros2 launch robo_bot room.launch.py robot_namespace:=robo1 spawn_x:=-2.0 spawn_y:=0.6`
  - Robot 2: `ros2 launch robo_bot room.launch.py start_gazebo:=false robot_namespace:=robo2 spawn_x:=-1.0 spawn_y:=0.6`
- Verified `colcon build --packages-select robo_bot` (`1 package finished [0.51s]`) and `xacro` -> `gz sdf -p` for both default (`""`) and `robot_namespace:=robo1`. Live multi-robot Gazebo spawning is unverified.

### Added Teach Pendant GUI controller (`teach_pendant.py`)

- Added [teach_pendant.py](src/robo_bot/scripts/teach_pendant.py) (installed via [CMakeLists.txt](src/robo_bot/CMakeLists.txt) and [package.xml](src/robo_bot/package.xml)) providing a `tkinter` + `rclpy` teach pendant:
  - Live namespace switcher (`robot_namespace` parameter or GUI `NS` input) for single or multi-robot operation.
  - **Emergency Stop (Space)**, hold-to-jog 8-way drive pad + `WASD`/arrow keys, linear (`0.05–0.80 m/s`) and angular (`0.20–2.00 rad/s`) speed sliders.
  - Top-plate lift slider (`0.000–0.045 m`) + **Raise**/**Lower** buttons on `/top_plate/position`.
  - Live telemetry readout (`/odom` pose & velocity, `/scan` min distance, `/ir_sensor/scan` floor distance, `/joint_states` `top_plate_joint`) and **Teach Pose** / **Go To Selected** waypoint playback.
- Run with:
  - Default robot: `ros2 run robo_bot teach_pendant.py`
  - Namespaced robot: `ros2 run robo_bot teach_pendant.py --ros-args -p robot_namespace:=robo1`
- Verified `colcon build --packages-select robo_bot` (`1 package finished [0.85s]`), `ros2 pkg executables robo_bot` (`robo_bot teach_pendant.py`), `python3 -m py_compile`, and `tkinter`/`rclpy` imports. Live GUI interaction against Gazebo is unverified.

### Added `base_footprint` link

- Added `base_footprint` as the root link in [drive_base.xacro](src/robo_bot/urdf/drive_base.xacro) with `base_joint` (`base_footprint` -> `base_link`, `xyz="0 0 0.030"`) and updated `DiffDrive` `<child_frame_id>` to `${tf_prefix}base_footprint`.
- Updated default `spawn_z` to `0.002` in [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) and `0.012` in [room.launch.py](src/robo_bot/launch/room.launch.py) to account for the `0.030 m` footprint-to-`base_link` offset.
- Verified `colcon build --packages-select robo_bot` (`1 package finished`) and `/opt/ros/lyrical/bin/xacro src/robo_bot/urdf/robo.urdf.xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`). Live Gazebo spawning with `base_footprint` is unverified.

### Added `bringup.launch.py` and Gazebo camera-follow GUI config

- Added [gazebo_gui.config](src/robo_bot/config/gazebo_gui.config) (installed via [CMakeLists.txt](src/robo_bot/CMakeLists.txt)) with `<camera_follow><target>robo</target>` in `MinimalScene` and wired it into [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) via `--gui-config` when `headless:=false`.
- Added [bringup.launch.py](src/robo_bot/launch/bringup.launch.py) with `sim:=false`, `rviz:=false`, `teach_pendant:=false`, `state_publisher_gui:=false`, `world:=room.sdf`, `spawn_x:=-1.5`, `spawn_y:=0.4`, `spawn_z:=0.012`, `robot_namespace:=''`, `headless:=false`, and `start_gazebo:=true`.
- Run with: `ros2 launch robo_bot bringup.launch.py sim:=true teach_pendant:=true` (optionally add `rviz:=true`, `state_publisher_gui:=true`).
- Verified `colcon build --packages-select robo_bot` (`1 package finished [0.80s]`) and `ros2 launch robo_bot bringup.launch.py --show-args`, and launched `bringup.launch.py sim:=true teach_pendant:=true` in the background. Live GUI camera-follow and RViz interaction remain unverified.

### Decorated `room_model_v1` and `room.sdf`

- Updated [model.sdf](src/robo_bot/models/room_model_v1/model.sdf) with distinct per-part colors and finishes (warm oak floor, cream plaster walls, brushed stainless fridge, walnut table, slate-blue/sage beds, granite kitchen top, teak/espresso cupboards).
- Decorated [room.sdf](src/robo_bot/worlds/room.sdf) with warm indoor ceiling lights (`hall_ceiling_light`, `kitchen_ceiling_light`, `bedroom1_light`, `bedroom2_light`), hall woven rug (`hall_rug`), `hall_sofa` with cushions, `hall_plant`, `wall_art_1`, `bedroom1_decor` (pillows, rug, lamp) & `desk_chair`, `bedroom2_decor` (pillows, nightstand, lamp), and `kitchen_decor` (stove pad, pot, fruit bowl, barstools).
- Verified `colcon build --packages-select robo_bot` and `gz sdf -k install/robo_bot/share/robo_bot/models/room_model_v1/model.sdf` (`Valid.`); `gz sdf -k install/robo_bot/share/robo_bot/worlds/room.sdf` showed only the expected standalone `model://room_model_v1` lookup notice outside Gazebo Sim. Relaunched `bringup.launch.py sim:=true teach_pendant:=true`.
- Reduced `wall.stl` height in [model.sdf](src/robo_bot/models/room_model_v1/model.sdf) via `<scale>1 1 0.16</scale>` (`0.40 m`, ~`2.5×` robot height) and lowered `wall_art_1` in [room.sdf](src/robo_bot/worlds/room.sdf) to `z = 0.24 m`; added `<camera_clip><near>0.75</near><far>200</far></camera_clip>` and elevated `<camera_follow>` offset (`-1.1 -0.6 0.95`) in [gazebo_gui.config](src/robo_bot/config/gazebo_gui.config) so walls near the camera clip out of view. Verified `colcon build --packages-select robo_bot` and `gz sdf -k model.sdf` (`Valid.`), and relaunched `bringup.launch.py sim:=true teach_pendant:=true`.

### Modularized `top_plate` into `actuator` module

- Moved `top_plate.xacro` into [src/robo_bot/urdf/actuators/top_plate.xacro](src/robo_bot/urdf/actuators/top_plate.xacro) and added [actuator.xacro](src/robo_bot/urdf/actuator.xacro) (`<xacro:actuator>` macro) so future actuators (such as a robotic arm) can be swapped in one place.
- Updated [robo.urdf.xacro](src/robo_bot/urdf/robo.urdf.xacro) to include `actuator.xacro` and instantiate `<xacro:actuator parent="chassis_link" ns_prefix="${ns_prefix}" tf_prefix="${tf_prefix}"/>`.
- Verified clean `colcon build --packages-select robo_bot` (`1 package finished`) and `/opt/ros/lyrical/bin/xacro` -> `gz sdf -p` for both default and `robot_namespace:=robo1`.

### Added stereo depth node (`stereo_depth.py`)

- Added [stereo_depth.py](src/robo_bot/scripts/stereo_depth.py) (installed via [CMakeLists.txt](src/robo_bot/CMakeLists.txt)) using OpenCV `StereoSGBM` + `cv_bridge` + `message_filters.ApproximateTimeSynchronizer` on `${ns_prefix}/camera/{left,right}/image_raw` and `${ns_prefix}/camera/left/camera_info` (`baseline=0.052 m`), publishing:
  - `${ns_prefix}/camera/depth/image_raw` (`32FC1`, metric depth in meters)
  - `${ns_prefix}/camera/depth/camera_info`
  - `${ns_prefix}/camera/depth/image_vis` (`rgb8` Turbo colormap preview when subscribed)
- Wired `stereo_depth.py` into [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) (`stereo_depth:=true` default).
- Verified `colcon build --packages-select robo_bot` (`1 package finished [1.11s]`), `ros2 pkg executables robo_bot` (`robo_bot stereo_depth.py`), and headless `bringup.launch.py sim:=true headless:=true` (`/camera/depth/image_raw`: `32FC1`, `1280×800`, `475,412` valid pixels, `0.531–4.841 m`, median `1.664 m`). Live RViz depth visualization remains unverified.

### Organized individual & combined launch files

- Individual launches:
  - [display.launch.py](src/robo_bot/launch/display.launch.py): handles `rviz`, `state_publisher_gui`, `start_rsp`, and `robot_namespace`.
  - [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py): handles Gazebo (`headless`, `world`, `spawn_x/y/z`), `stereo_depth`, `teach_pendant`, and `robot_namespace`.
  - [web_control.launch.py](src/robo_bot/launch/web_control.launch.py): handles `web_control.py` + `rosbridge_websocket` (`port`, `robot_namespace`).
- Combined launch:
  - [bringup.launch.py](src/robo_bot/launch/bringup.launch.py): composes `sim` (`headless`, `stereo_depth`, `world`, `spawn_x/y/z`), `rviz`, `state_publisher_gui`, `teach_pendant`, `web_control` (`port`), and `robot_namespace` (all mode flags default `false`, `world` defaults to `room.sdf`).
- Verified `colcon build --packages-select robo_bot` (`1 package finished`) and `--show-args` on `display.launch.py`, `gazebo.launch.py`, `web_control.launch.py`, and `bringup.launch.py`. Removed the redundant `room.launch.py` (use `bringup.launch.py sim:=true` for `room.sdf`).

### Fixed `top_plate` full-stroke wobble & switched IR sensor to downward line-following camera

- Updated [top_plate.xacro](src/robo_bot/urdf/actuators/top_plate.xacro): replaced the 50k-triangle STL collision with a clean tray cylinder (`radius=0.10`, `length=0.025`), added `<dynamics damping="1.5" friction="0.0"/>`, and tuned `JointPositionController` (`p_gain=800.0`, `i_gain=400.0`, `d_gain=50.0`, `i_max=10.0`) so `top_plate_joint` reaches full extension without chatter or wobble.
- Updated [ir_module.xacro](src/robo_bot/urdf/sensors/ir_module.xacro): switched `ir_sensor` from `gpu_lidar` to a downward-facing line-following `camera` (`64×32`, `90°` FOV, `30 Hz`) on `${ns_prefix}/ir_sensor/image_raw` and `${ns_prefix}/ir_sensor/camera_info`, and widened `ir_spot_light` (`inner_angle=1.2`, `outer_angle=1.8`, `range=0.6`, `cast_shadows=false`) to cover the full IR sensor field of view.
- Updated [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py) `ros_gz_bridge` and [teach_pendant.py](src/robo_bot/scripts/teach_pendant.py) for `/ir_sensor/image_raw`.
- Verified `colcon build --packages-select robo_bot` (`1 package finished [0.61s]`), `xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`), and headless `bringup.launch.py sim:=true headless:=true stereo_depth:=false`: `/top_plate/position` `0.045` reached `0.04476 m` (`0.00001 m` tail spread, zero wobble) and `/ir_sensor/image_raw` published `rgb8 64×32`. Live GUI line-following visual check remains unverified.

### Replaced wheel/caster STL collisions with cylinders and spheres

- Updated [drive_base.xacro](src/robo_bot/urdf/drive_base.xacro): replaced `left_wheel_link` and `right_wheel_link` STL collisions with `<cylinder radius="0.033" length="0.025"/>`, and replaced `front_caster_link` and `rear_caster_link` STL collisions with `<sphere radius="0.011"/>` at `xyz="0.1035 0 -0.019"` (flush at `z = -0.030 m` with the drive wheels to eliminate forward/backward rocking).
- Verified `colcon build --packages-select robo_bot` (`1 package finished [0.58s]`), `xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`), and headless `bringup.launch.py sim:=true headless:=true stereo_depth:=false` forward/reverse driving (`0.0 -> 0.5184 -> -0.1188 m`). Live GUI visual check remains unverified.

### Fixed `stereo_depth.py` `rgb8` publishing & RViz `Target Frame`

- Fixed `KeyError: 16` in [stereo_depth.py](src/robo_bot/scripts/stereo_depth.py) when publishing `/camera/depth/image_vis` (`rgb8`) by populating `sensor_msgs/msg/Image` directly from `vis_rgb.tobytes()` instead of `cv_bridge.cv2_to_imgmsg(..., 'rgb8')`.
- Updated [robo.rviz](src/robo_bot/rviz/robo.rviz): changed `Orbit` view `Target Frame` from `base_link` to `<Fixed Frame>` (`odom`) so LiDAR scan points stay fixed in the world while the robot rotates, and added an enabled `Stereo Depth` `Image` display subscribed to `/camera/depth/image_vis`.
- Verified `colcon build --packages-select robo_bot` (`1 package finished`) and `py_compile`, and relaunched `bringup.launch.py sim:=true rviz:=true teach_pendant:=true`. Live RViz depth image and stationary-scan rotation remain to be visually confirmed in the GUI.

### Added 9-DOF IMU (gyro, accelerometer, magnetometer) from SolidCraft

- Grouped `imu` in SolidCraft (`robo.sc`) into `imu_link` with rigid `imu_joint` to `chassis_link`, saved `robo.sc`, and exported/copied `robo_urdf-imu_link.stl` into [src/robo_bot/meshes](src/robo_bot/meshes).
- Created [imu.xacro](src/robo_bot/urdf/sensors/imu.xacro) with Gazebo `imu` (`100 Hz`, `${ns_prefix}/imu/data`) and `magnetometer` (`50 Hz`, `${ns_prefix}/imu/mag`) sensors, and wired `<xacro:imu>` into [sensors.xacro](src/robo_bot/urdf/sensors.xacro).
- Added `gz-sim-imu-system`, `gz-sim-magnetometer-system`, and `<magnetic_field>6e-06 2.3e-05 -4.2e-05</magnetic_field>` to [room.sdf](src/robo_bot/worlds/room.sdf) and [empty.sdf](src/robo_bot/worlds/empty.sdf), and bridged `${ns_prefix}/imu/data` and `${ns_prefix}/imu/mag` in [gazebo.launch.py](src/robo_bot/launch/gazebo.launch.py).
- Verified `colcon build --packages-select robo_bot` (`1 package finished [0.68s]`), `xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`), and headless `bringup.launch.py sim:=true headless:=true stereo_depth:=false`: `/imu/data` (`linear_acceleration.z = 9.808 m/s²`) and `/imu/mag` (`(6.0e-6, 2.3e-5, -4.2e-5) T`).

### Reduced rotational wheel slip / odometry drift

- Updated [drive_base.xacro](src/robo_bot/urdf/drive_base.xacro): narrowed drive wheel collision cylinders to `length="0.006"` (`radius="0.033"`), increased wheel contact grip (`mu1=10.0`, `mu2=10.0`, `kp=1000000.0`, `kd=100.0`), and gave casters `0.2 mm` clearance (`xyz="0.1035 0 -0.0188"`) so full robot weight rests on the drive wheels.
- Verified in headless Gazebo (`bringup.launch.py sim:=true headless:=true stereo_depth:=false`) during a `2.5 s` `0.8 rad/s` rotation: `odom` vs `imu` yaw error dropped from `+15.51°` (`18.7%`) to `-2.61°` (`2.4%`: `odom_dyaw=105.52°`, `imu_dyaw=108.12°`).

### Split `robo_bot` into multi-package structure

- Replaced monolithic `src/robo_bot` with 4 ROS 2 packages:
  - [src/robo_description](src/robo_description): `urdf/` (`robo.urdf.xacro`, `drive_base.xacro`, `actuator.xacro`, `actuators/`, `sensors.xacro`, `sensors/`), `meshes/`, `rviz/robo.rviz`, and `launch/display.launch.py`.
  - [src/robo_gazebo](src/robo_gazebo): `config/gazebo_gui.config`, `models/room_model_v1/`, `worlds/` (`empty.sdf`, `room.sdf`), and `launch/gazebo.launch.py`.
  - [src/robo_control](src/robo_control): `scripts/` (`teach_pendant.py`, `stereo_depth.py`, `web_control.py`) and `launch/web_control.launch.py`.
  - [src/robo_bringup](src/robo_bringup): `launch/bringup.launch.py` composing `robo_description`, `robo_gazebo`, and `robo_control`.
- Updated [commands.md](commands.md), [website/model.js](website/model.js), [website/simulation.js](website/simulation.js), and [website/description.mjs](website/description.mjs) to point to the split package paths.
- Run with:
  - Build: `colcon build --packages-select robo_description robo_gazebo robo_control robo_bringup`
  - Combined bringup: `ros2 launch robo_bringup bringup.launch.py sim:=true rviz:=true teach_pendant:=true web_control:=true`
  - Individual: `ros2 launch robo_description display.launch.py`, `ros2 launch robo_gazebo gazebo.launch.py`, `ros2 launch robo_control web_control.launch.py`
- Verified `colcon build --packages-select robo_description robo_gazebo robo_control robo_bringup` (`4 packages finished [9.16s]`), `xacro` -> `gz sdf -p` (`URDF -> SDF conversion valid`), `ros2 pkg executables robo_control`, and `--show-args` on all 4 launch files. Live Gazebo run after the package split is unverified.

### Website migration to Robo

- Replaced the previous robot website model and factory dashboard with the current `robo_bot` platform. The [description plugin](website/description.mjs) expands the source Xacro, and the [model viewer](website/model.js) loads the original STL meshes, material colors, link transforms and component metadata. Xacro includes use relative paths for ROS-independent static builds.
- The [browser simulation](website/simulation.js) now supports manual differential drive, the 45 mm lift plate and left/right stereo views on the empty world using simplified MuJoCo collision geometry.
- The [dashboard](website/dashboard.js) displays live robot-relative YDLIDAR scans, downward IR range, odometry, velocity and top plate height. The [ROS web control relay](src/robo_bot/scripts/web_control.py) and [launch](src/robo_bot/launch/web_control.launch.py) provide localhost-only, optionally namespaced control with stale-command stopping. Removed obsolete line-following demo assets, factory/fleet map code and unused dependencies from the website.
- Run `ros2 launch robo_bot bringup.launch.py sim:=true`, then `ros2 launch robo_bot web_control.launch.py` in a sourced terminal. From `website/`, run `npm run dev` or `npm run build` to generate the static site and `dist/Robo.html`. See [commands.md](commands.md) and [website/README.md](website/README.md).
- Verified `colcon build --packages-select robo_bot`, Xacro expansion, web control launch arguments, `npm run build`, `npm test` and `npm test -- --dev`. Both browser test runs passed component inspection, manual simulation and stereo views, dashboard controls with mocked ROS messages, mobile layout and the portable file. A temporary Xacro fixture confirmed that changing an included file refreshes the displayed mass. An isolated ROS domain with synthetic telemetry verified real rosbridge command forwarding, drive limits, stale-command stopping and the 45 mm lift limit. Live dashboard control against Gazebo is unverified.

### Vercel deployment build fix

- Restored the two optional Rolldown WASM dependencies (`@emnapi/core` and `@emnapi/runtime`, both `2.0.0-beta.2`) in [website/package-lock.json](website/package-lock.json), resolving Vercel's `npm ci` lockfile validation error.
- Updated [.vercelignore](.vercelignore) to include the Robo Xacro, STL meshes and empty simulation world. [build-vercel.sh](website/build-vercel.sh) clears inherited Python paths so its Xacro installation is isolated.
- Verified a clean `npm ci --include=dev --no-audit --no-fund` and `npm run build:vercel` in a temporary source tree filtered by the deployment ignore rules. All required model files were present and Vite produced the static `dist/` output. GitHub reported the Vercel deployment for commit `0daeb14` as successful (Deployment has completed).

### Authenticated remote Robo dashboard

- Connected `robo.hitesh.sbs` to the Vercel site and `bridge.hitesh.sbs` to the named Cloudflare Tunnel `robo-bridge`. Configured the laptop's local `~/.cloudflared/robo-bridge.yml` to require the Cloudflare Access application token before forwarding to the ROS bridge at `127.0.0.1:9090`. The enabled user service `robo-bridge-tunnel.service` keeps the connector running while the user session is active.
- See [website/README.md#remote-dashboard-over-cloudflare-tunnel](website/README.md#remote-dashboard-over-cloudflare-tunnel) for authentication, connection and service commands. Launch Gazebo and the relay with `ros2 launch robo_bot bringup.launch.py sim:=true web_control:=true`. Tunnel certificates and credentials remain local to the laptop.
- Verified the public DNS records, the Vercel site HTTPS response (200), successful Cloudflare tunnel configuration validation, four active connector connections, anonymous WebSocket redirect to the correct Access application (302), and the local ROS WebSocket handshake with live odometry and `/web/ready=true`. The laptop’s upstream Wi-Fi DNS cached stale records; temporarily selected Cloudflare public DNS with `resolvectl dns wlp62s0 1.1.1.1 1.0.0.1` and verified normal HTTPS requests returned 200 for Robo and 302 for the Access-protected bridge. The change is runtime-only and can be reverted with `resolvectl revert wlp62s0`. Authenticated remote browser telemetry and drive remain to be verified.

