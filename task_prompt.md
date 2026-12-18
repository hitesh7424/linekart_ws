Continue developing our existing ROS 2 robot project from its current state. Complete all the following stages sequentially and autonomously. I will be working on other tasks while you implement these changes.

Do not wait for my approval after every stage. Complete each stage, validate it, fix any issues, and proceed to the next stage automatically. Only request my intervention if there is a critical blocker, a destructive operation, or a major mechanical design decision.

## General development instructions

- Review the complete current repository before making changes.
- Treat the current source code as the primary source of truth.
- Preserve all existing working functionality.
- Use our existing ROS 2 distribution, Gazebo version and development environment.
- Do not rebuild the project from scratch.
- Maintain clean, modular and scalable package architecture.
- Identify misplaced scripts, incorrect package responsibilities, unnecessary dependencies, circular dependencies and duplicated functionality.
- Automatically correct verified architectural conflicts.
- Do not modify robot dimensions, CAD models, sensor mounting positions, wheel geometry or lifting mechanism unnecessarily.
- Use configurable YAML files instead of hardcoded parameters wherever appropriate.
- Maintain backward compatibility with existing launch commands wherever possible.
- Do not overwrite unrelated user changes or perform destructive Git operations.
- Do not fabricate test results, sensor data or successful builds.
- Maintain a development task checklist and update it continuously.

---

# Stage 1 — Package restructuring and responsibility separation

Review our existing packages and reorganize them according to their actual responsibilities.

## robo_description

Responsible for:

- URDF and Xacro.
- Robot geometry.
- STL meshes.
- Materials.
- Collision geometry.
- Inertial properties.
- Joint definitions.
- Sensor mounting definitions.
- Robot visualization.

Keep simulation-independent robot description elements separate from Gazebo-specific configurations wherever practical.

## robo_gazebo

Responsible for:

- Gazebo simulation.
- Simulation worlds.
- Environment models.
- Robot spawning.
- Gazebo plugins.
- ROS-Gazebo bridges.
- Simulation-specific configurations.
- Simulated sensor and actuator interfaces.

Remove direct launching of unrelated application nodes, including stereo processing, teach pendant and web interfaces.

## robo_perception — New package

Move `stereo_depth.py` from `robo_control` into this package.

Responsible for:

- Stereo image processing.
- Disparity calculation.
- Depth estimation.
- Camera calibration processing.
- Point-cloud generation, where supported.
- Future sensor processing algorithms.

Move associated OpenCV, NumPy, cv_bridge and message_filters dependencies into this package.

Create appropriate launch files and YAML configurations.

## robo_teleop — New package

Move `teach_pendant.py` from `robo_control` into this package.

Responsible for:

- Teach pendant.
- Manual operator controls.
- Keyboard control, where applicable.
- Future joystick integration.

The teleoperation package must not directly bypass centralized robot safety or actuator control.

## robo_web_bridge — New package

Move `web_control.py` and `web_control.launch.py` from `robo_control` into this package.

Responsible for:

- ROS-to-web communication.
- Rosbridge integration.
- Website command handling.
- Telemetry communication.
- Web interface validation.
- Navigation action communication.

Keep robot-level safety logic inside robo_control rather than duplicating it within the web interface.

## robo_control

Retain this package for:

- Centralized command arbitration.
- Robot operating modes.
- Velocity limiting.
- Acceleration limiting.
- Actuator control.
- Lifting mechanism control.
- Safety interlocks.
- Emergency stop.
- Watchdogs.
- Controller ownership.
- Command validation.

## robo_bringup

Responsible for:

- Central launch orchestration.
- Composing required packages.
- Operating mode selection.
- Simulation and future hardware bringup.
- Launch argument management.
- Startup sequencing.

Individual packages must remain independently launchable wherever practical.

## Package restructuring requirements

- Inspect every existing script and configuration file.
- Move files into the appropriate package based on their actual functionality.
- Identify additional misplaced files beyond those explicitly mentioned.
- Update all package.xml files.
- Update all CMakeLists.txt and Python installation configurations.
- Correct executable installation permissions.
- Update package-relative paths.
- Update all launch references.
- Remove obsolete dependencies.
- Declare all directly used dependencies.
- Eliminate circular dependencies.
- Remove unnecessary dependency of robo_gazebo on robo_control after refactoring.
- Preserve existing ROS interfaces where possible.
- Avoid creating empty future packages.

Build the complete workspace and perform regression testing before continuing.

---

# Stage 2 — Launch architecture, TF and sensor corrections

Audit and correct the existing launch system.

Address the following previously identified issues, verifying whether they still exist:

1. The simulation clock bridge must work when Gazebo is started internally or externally.
2. Prevent duplicate clock bridges.
3. Propagate `use_sim_time` correctly across all simulation-dependent nodes, including RViz.
4. Prevent joint_state_publisher_gui from competing with Gazebo joint state publication.
5. Ensure robot_state_publisher is launched exactly once per robot.
6. Correct hardcoded RViz topic names and fixed-frame assumptions.
7. Ensure compatibility with the existing robot namespace configuration.
8. Establish consistent TF frame naming and ownership.
9. Verify sensor frame IDs and optical frame conventions.
10. Correct obsolete IR sensor references.

The current IR sensor uses a downward-facing camera. Inspect its actual published topics and remove obsolete assumptions that it publishes LaserScan messages.

Update the website dashboard, rosbridge permissions, launch configurations and documentation accordingly.

Also verify:

- LiDAR scan validity.
- IMU orientation and angular velocity.
- Wheel odometry.
- Camera calibration.
- Stereo camera baseline.
- Stereo image synchronization.
- Depth estimation accuracy.
- Camera optical transforms.
- Sensor QoS compatibility.
- Sensor timestamps.
- Simulation resource paths.
- Robot spawning readiness.
- Lifting mechanism limits.
- Robot physics stability.

Validate normal simulation, headless simulation, RViz-only mode, externally started Gazebo and namespaced operation.

Create an accurate inventory of ROS topics, services, actions, nodes and TF transforms.

Separate historical LineKart documentation from current robot functionality.

---

# Stage 3 — Centralized robot control and safety

Implement a centralized control pipeline inside robo_control.

Currently, multiple operator interfaces may publish directly to the same velocity and lifting command topics. Resolve these conflicts before implementing autonomous navigation.

## Velocity command architecture

Establish separate command inputs for:

- Teach pendant.
- Website.
- Keyboard or joystick, where applicable.
- Autonomous navigation.
- Future docking controller.

Use twist_mux or an equivalent reliable command arbitration mechanism.

Only the final safety-controlled output should publish to the actual robot drive command topic.

Handle Twist and TwistStamped compatibility according to the installed ROS 2 distribution and controller interfaces.

## Robot operating modes

Implement explicit operating modes:

- Idle.
- Manual.
- Autonomous.
- Emergency stopped.
- Fault.

Ensure safe transitions between modes.

Prevent stale commands from resuming movement after reconnecting, resetting or switching modes.

## Centralized safety

Implement:

- Maximum linear velocity.
- Maximum angular velocity.
- Acceleration and deceleration limits.
- Command timeout.
- Invalid command rejection.
- Stale odometry detection.
- Sensor health monitoring.
- Controller watchdog.
- Latched software emergency stop.
- Explicit emergency-stop reset.
- Safe controller shutdown.
- Downstream command timeout or equivalent fail-safe.

Use the existing values as initial parameters, after verifying them against the current implementation:

- Maximum linear velocity: 0.33 m/s.
- Maximum angular velocity: 2.0 rad/s.
- Web command timeout: 350 ms.
- Odometry freshness timeout: 500 ms.
- Maximum lifting height: 45 mm.
- Wheel radius: 33 mm.
- Wheel separation: 207 mm.

Do not change mechanical parameters without checking the actual robot description.

Use appropriate clock sources for safety watchdogs so that paused simulation or clock interruptions do not leave unsafe stale commands active.

## Lifting mechanism

Centralize lifting commands.

Implement:

- Position command validation.
- Minimum and maximum lifting limits.
- Actuator readiness.
- Position feedback.
- Motion status.
- Lift timeout.
- Fault handling.
- Safe lifting and driving interlocks.

Prevent lifting during unsafe robot movement and prevent driving during unsafe lift transitions.

Ensure the teach pendant and website use the centralized actuator interface.

## Control telemetry

Publish appropriate status information for:

- Current operating mode.
- Active command source.
- Emergency-stop status.
- Controller readiness.
- Safety faults.
- Lift position.
- Lift motion status.
- Sensor health.

Test simultaneous command sources, invalid commands, browser disconnection, controller crashes, watchdog timeouts, emergency stopping and lifting interlocks.

This software safety system must not be represented as a replacement for physical hardware emergency-stop circuitry.

---

# Stage 4 — EKF sensor fusion and localization

Create a dedicated `robo_localization` package.

Integrate robot_localization using the existing wheel odometry and IMU.

Before configuring EKF, inspect:

- Actual topic names.
- Message types.
- Sensor frequencies.
- Timestamps.
- Frame IDs.
- Covariance values.
- IMU orientation validity.
- Wheel odometry accuracy.

Implement:

- Two-dimensional EKF localization.
- Appropriate wheel velocity fusion.
- IMU angular velocity and orientation fusion where valid.
- Configurable covariance values.
- Sensor timeouts.
- Appropriate filter frequency.
- Simulation-time support.
- Namespace compatibility.

Preserve raw wheel odometry and publish filtered odometry through a dedicated topic.

Expected interfaces, subject to verification:

- Input: `/odom`
- Input: `/imu/data`
- Output: `/odometry/filtered`

Avoid double-counting correlated measurements.

Ensure EKF becomes the sole publisher of the odom-to-base transform when localization is enabled.

Disable conflicting odometry TF publication from Gazebo without disabling the raw odometry measurements required by EKF.

Preserve original odometry TF behaviour when localization is disabled.

Create:

- EKF YAML configuration.
- Localization launch file.
- Required package dependencies.
- Bringup integration.
- RViz visualization.

## Localization validation

Perform:

- Straight-line movement.
- Forward and backward movement.
- 90-degree rotation.
- 180-degree rotation.
- 360-degree rotation.
- Square-path movement.
- Stationary drift test.
- Combined linear and angular movement.

Compare raw odometry and filtered odometry against Gazebo ground truth where available.

Measure:

- Position error.
- Orientation error.
- Translational drift.
- Rotational drift.

Do not claim improved accuracy unless supported by actual measurements.

---

# Stage 5 — SLAM Toolbox and mapping

Create a dedicated `robo_mapping` package.

Integrate SLAM Toolbox using our existing LiDAR and validated localization system.

Implement:

- Online asynchronous mapping.
- Scan matching.
- Loop closure.
- Real-time occupancy-grid map.
- Map saving.
- Saved-map loading workflow.
- Serialized pose-graph saving and loading where supported.
- Mapping-specific RViz configuration.

Configure mapping parameters according to our actual LiDAR specifications, sensor placement, robot dimensions and indoor environment.

Maintain correct TF ownership:

- SLAM Toolbox publishes map to odom.
- EKF publishes odom to the robot base frame.
- Robot state publisher publishes robot body and sensor transforms.

Adapt frame names to the actual repository.

Create:

- Mapping YAML configuration.
- Mapping launch file.
- Maps directory.
- Mapping RViz configuration.
- Bringup integration.

Generate a map of the existing furnished Gazebo environment if runtime execution is available.

Validate:

- Wall alignment.
- Obstacle representation.
- Map consistency.
- Robot pose accuracy.
- Loop closure.
- Map saving.
- Saved-map loading.

Keep manual mapping controls routed through the centralized control and safety pipeline.

---

# Stage 6 — Nav2 autonomous navigation

Create a dedicated `robo_navigation` package.

Integrate Nav2 using our validated localization system and SLAM-generated maps.

Implement the required compatible components:

- Map server.
- AMCL.
- Planner server.
- Controller server.
- Behaviour server.
- BT navigator.
- Lifecycle manager.
- Global costmap.
- Local costmap.
- Velocity smoother, where appropriate.
- Collision monitor, where supported.
- Progress checker.
- Goal checker.

Ensure AMCL and SLAM Toolbox never simultaneously publish conflicting map-to-odom transforms.

Support separate mapping and saved-map navigation modes.

## Robot-specific navigation configuration

Derive the actual robot footprint from its URDF and collision geometry.

Do not copy generic TurtleBot configurations or historical LineKart configurations without validating their compatibility.

Configure:

- Robot footprint.
- Robot turning capabilities.
- Maximum linear and angular velocities.
- Acceleration limits.
- Deceleration limits.
- Goal position tolerance.
- Goal orientation tolerance.
- Obstacle inflation.
- Costmap resolution.
- Planner frequency.
- Controller frequency.
- Progress checking.
- Recovery behaviours.

Select appropriate planning and control algorithms for our differential-drive robot.

Use LiDAR as the primary obstacle detection sensor.

Integrate stereo depth as an optional obstacle source only after validating its accuracy, optical frames and performance.

## Navigation safety

Route all Nav2 velocity commands through the centralized autonomous command input.

Never allow Nav2 to bypass robot safety.

Implement:

- Navigation goal cancellation.
- Manual override.
- Safe operating mode transitions.
- Emergency stopping.
- Unreachable goal handling.
- Recovery from blocked paths.
- Safe handling of unavailable sensor data.
- Safe handling of localization failures.

Ensure navigation goals are cancelled or safely suspended when switching to manual mode or entering emergency stop.

## Navigation testing

Test:

- Nearby destination.
- Long-distance indoor destination.
- Static obstacle avoidance.
- Dynamic obstacle avoidance.
- Narrow passage navigation.
- Multiple sequential destinations.
- Goal cancellation.
- Unreachable destinations.
- Blocked paths.
- Recovery behaviours.
- Emergency stopping.

Record actual:

- Navigation success rate.
- Goal position error.
- Goal orientation error.
- Travel time.
- Distance travelled.
- Collision count.
- Recovery outcomes.

---

# Stage 7 — Unified bringup and operating modes

Extend robo_bringup to provide a clean and consistent launch interface.

Support operating modes equivalent to:

## Manual simulation

- Gazebo.
- Robot description.
- Sensors.
- Centralized control.
- Perception.
- Optional teach pendant.
- Optional website connection.
- Optional RViz.

## Mapping

- Gazebo.
- Robot description.
- Sensors.
- Centralized control.
- EKF.
- SLAM Toolbox.
- RViz.
- Manual controls.
- Optional website connection.

## Autonomous navigation

- Gazebo.
- Robot description.
- Sensors.
- Centralized control.
- EKF.
- Map server.
- AMCL.
- Nav2.
- RViz.
- Optional website connection.

## Visualization-only mode

- Robot description.
- Robot state publisher.
- Appropriate joint state publisher.
- RViz.
- No unnecessary simulation or navigation processes.

## Future hardware mode

Prepare clean integration boundaries for future physical hardware drivers without implementing fake hardware interfaces.

Support configurable launch arguments for:

- Simulation.
- RViz.
- Simulation time.
- World selection.
- Robot namespace.
- Localization.
- Mapping.
- Navigation.
- Map file.
- Perception.
- Teach pendant.
- Website connection.
- Headless execution.

Preserve existing launch arguments where possible.

Validate incompatible launch combinations and provide clear error messages.

Ensure correct startup sequencing, lifecycle activation and shutdown behaviour.

---

# Stage 8 — Website and autonomous navigation integration

Extend the existing website and robo_web_bridge.

Preserve:

- Existing website design.
- Robot explorer.
- Existing manual controls.
- Existing lifting controls.
- Existing sensor visualizations.
- Browser-based MuJoCo simulation.
- Existing responsive layouts.

Do not unnecessarily rebuild the website or replace its current technology stack.

Implement:

- Live ROS connection status.
- Robot operating mode.
- Live occupancy-grid map.
- Robot position and orientation.
- LiDAR visualization.
- Raw and filtered odometry.
- Global planned path.
- Local planned path.
- Navigation status.
- Interactive destination selection.
- Goal orientation selection.
- Navigation start.
- Goal cancellation.
- Emergency stop.
- Emergency-stop reset.
- Controller ownership.
- Sensor health.
- Lift position.
- Actuator readiness.
- Fault reporting.

Use the Nav2 NavigateToPose action through an appropriately restricted and validated ROS interface.

Correctly transform map pixels into world coordinates using:

- Map resolution.
- Map origin.
- Map orientation.
- Image coordinate conventions.

Display navigation states including:

- Idle.
- Planning.
- Navigating.
- Recovering.
- Goal reached.
- Goal cancelled.
- Failed.
- Emergency stopped.
- Disconnected.

Clearly distinguish:

- Live Gazebo-connected operation.
- Browser-only MuJoCo simulation.
- Future physical robot operation.

Do not present fabricated telemetry as live ROS data.

Ensure browser disconnection cannot leave stale manual movement commands active.

Review rosbridge permissions and allow only the specific topics, services and actions required.

Preserve localhost-only access unless a secure remote-access architecture is explicitly required.

Test the complete workflow from selecting a destination on the website map to autonomous robot movement, obstacle avoidance, goal completion and cancellation.

---

# Stage 9 — Comprehensive architecture and code-quality audit

After implementing the previous stages, review the entire repository again.

Identify and fix:

- Scripts located in incorrect packages.
- Incorrect package responsibilities.
- Circular dependencies.
- Duplicate functionality.
- Duplicate ROS nodes.
- Duplicate TF publishers.
- Competing velocity publishers.
- Competing actuator publishers.
- Unused imports.
- Undeclared dependencies.
- Obsolete launch files.
- Broken installation paths.
- Hardcoded absolute paths.
- Inconsistent topic names.
- Incorrect message types.
- Namespace conflicts.
- QoS incompatibilities.
- Simulation-time inconsistencies.
- Incorrect coordinate frames.
- Invalid parameter configurations.
- Unhandled exceptions.
- Unsafe command handling.
- Outdated website interfaces.
- Obsolete documentation.

Do not introduce unnecessary architectural complexity or split packages without a meaningful responsibility boundary.

The intended package structure is:

```text
robo_ws/
├── src/
│   ├── robo_description/
│   ├── robo_gazebo/
│   ├── robo_control/
│   ├── robo_perception/
│   ├── robo_teleop/
│   ├── robo_web_bridge/
│   ├── robo_localization/
│   ├── robo_mapping/
│   ├── robo_navigation/
│   └── robo_bringup/
├── website/
├── docs/
├── README.md
├── CHANGELOG.md
└── commands.md
```

Adapt this structure if the actual implementation requires a better arrangement, but document the reason.

Do not create empty packages for future functionality.

---

# Stage 10 — Automated testing and final validation

Create appropriate automated tests for:

- Package builds.
- Python syntax and imports.
- Xacro processing.
- URDF validity.
- Launch file validity.
- YAML configuration validity.
- Required topic availability.
- TF connectivity.
- Sensor publication.
- Sensor message validity.
- Command arbitration.
- Velocity limits.
- Command timeouts.
- Emergency stop.
- Lift limits and interlocks.
- Localization.
- Mapping.
- Map loading.
- Navigation action availability.
- Navigation goal cancellation.
- Website communication.

Use compatible ROS 2 testing tools and launch testing wherever appropriate.

Run the complete workspace build and available tests.

Resolve all verified critical errors.

Perform regression testing to ensure existing functionality remains operational.

Do not mark unavailable or unexecuted runtime tests as passed.

---

# Stage 11 — Documentation and development records

Update all relevant documentation to reflect the actual final implementation.

Maintain:

- README.md.
- CHANGELOG.md.
- commands.md.
- Package-specific documentation.
- Architecture documentation.
- Test reports.
- Troubleshooting documentation.

Document:

- Final repository structure.
- Package responsibilities.
- Package dependency graph.
- ROS node architecture.
- Topic inventory.
- Service inventory.
- Action inventory.
- Message types.
- TF hierarchy and ownership.
- Control and safety architecture.
- Simulation architecture.
- Localization architecture.
- Mapping architecture.
- Navigation architecture.
- Website communication architecture.
- Installation requirements.
- Build commands.
- Manual simulation commands.
- Mapping commands.
- Map-saving commands.
- Autonomous navigation commands.
- Website startup commands.
- Testing commands.
- Known limitations.

Record each development stage with:

- Files created.
- Files moved.
- Files modified.
- Files removed and reasons.
- Technical decisions.
- Bugs identified.
- Bugs fixed.
- Commands executed.
- Actual test results.
- Remaining issues.

Ensure historical documentation is clearly separated from current functionality.

---

# Autonomous execution rules

Complete all stages in the specified order without waiting for approval between stages.

For every stage:

1. Inspect the relevant existing implementation.
2. Identify conflicts and required improvements.
3. Implement actual source-code changes.
4. Update dependencies and configurations.
5. Build and test.
6. Fix verified issues.
7. Update documentation and development logs.
8. Mark the stage as completed, partially completed or blocked.
9. Proceed automatically to the next stage when its prerequisites are satisfied.

If a non-critical issue cannot be resolved, document it and continue with independent tasks.

If a critical prerequisite fails, do not build dependent functionality on an unverified foundation. Continue with independent work wherever possible.

If ROS 2, Gazebo or required dependencies are unavailable in the current environment:

- Perform all possible static validation.
- Implement compatible source code and configurations.
- Document the missing runtime requirements.
- Provide exact commands required for local validation.
- Clearly mark affected functionality as runtime-unverified.
- Continue with independent development tasks.

Do not repeatedly ask me questions that can be answered by inspecting the repository, existing documentation or installed environment.

Do not stop after providing a plan. Execute the implementation.

Do not perform destructive operations, unrestricted system modifications, privileged installations or irreversible changes without approval.

---

# Final milestone acceptance criteria

The development milestone is complete when:

- All packages have clear responsibilities.
- No unnecessary circular dependencies exist.
- The workspace builds successfully.
- Existing robot geometry and mechanical functionality are preserved.
- Gazebo simulation operates correctly.
- Existing sensors remain functional.
- Manual control works through centralized safety.
- Emergency stopping and command timeouts work.
- Lifting commands are centrally controlled.
- EKF publishes valid filtered odometry.
- TF ownership is consistent and conflict-free.
- SLAM Toolbox can generate and save maps.
- Saved maps can be loaded.
- Nav2 can execute autonomous navigation goals.
- The robot avoids obstacles during validated tests.
- The website displays live mapping and navigation information.
- Website destination selection initiates autonomous navigation.
- Navigation cancellation and manual override work safely.
- Existing MuJoCo functionality remains intact.
- Documentation accurately reflects the implementation.
- All unverified functionality and remaining limitations are explicitly documented.

# Final report

After completing all available stages, provide a consolidated report containing:

1. Overall development status.
2. Final package structure.
3. Architectural changes.
4. Scripts and configurations moved between packages.
5. All identified conflicts and their resolutions.
6. New functionality implemented.
7. Build results.
8. Automated test results.
9. Simulation validation results.
10. Localization accuracy measurements.
11. Mapping results.
12. Navigation performance measurements.
13. Website integration results.
14. Exact commands to operate the complete system.
15. Remaining bugs, blockers and unverified functionality.
16. Recommended next development tasks.

Do not implement automatic charging, precision docking, IR line following, automated material pickup, mission scheduling, fleet management or physical hardware drivers during this milestone. These will be handled in the next development phase after the autonomous navigation foundation is stable.

Begin implementation immediately from Stage 1 and continue autonomously through all remaining stages.