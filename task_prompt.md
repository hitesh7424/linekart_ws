Continue from our current implementation. The package restructuring, EKF, SLAM, Nav2, website integration, center wide-angle camera and ArUco docking station have already been implemented.

Complete the following tasks sequentially and autonomously without waiting for approval between stages.

### Stage 1 — Fix remaining safety and architecture issues

Review and correct the following identified issues:

- In safety_controller.py, enforce appropriate LiDAR, IMU, odometry and localization health requirements for autonomous operation, rather than only reporting sensor health.
- Use a steady-clock safety timer that remains effective during simulated clock interruptions.
- Implement explicit and persistent IDLE and FAULT states.
- Prevent stale commands from resuming after faults, emergency-stop resets, controller recovery or operating-mode transitions.
- Verify downstream drive watchdog behaviour during abrupt safety controller termination.
- Ensure lift faults produce appropriate movement restrictions and recovery requirements.
- In nav_safety_bridge.py, verify cancellation results, retry failed cancellation requests and handle lost action servers.
- In dashboard.js, transform robot pose into the map frame using actual TF data rather than directly plotting odometry coordinates.
- In slam_map_sync.py, implement reliable map persistence, save-result validation and protection against interrupted writes.
- Prevent incorrect automatic map selection for unknown Gazebo worlds.
- Expand the existing automated tests to cover runtime safety and navigation functionality.

Preserve the existing ten-package architecture.

### Stage 2 — Complete autonomous navigation validation

Perform comprehensive Gazebo testing before implementing docking.

Test saved-map navigation and simultaneous SLAM/navigation modes.

Validate successful goal completion, static and dynamic obstacle avoidance, narrow passage navigation, recovery behaviours, manual override, emergency stopping and sequential navigation goals.

Test both default and namespaced operation.

Measure goal position error, orientation error, navigation duration, path length, stopping distance and collision count.

Fix verified navigation problems and record actual results.

### Stage 3 — ArUco marker detection

Extend robo_perception with an ArUco detection node.

Use our existing center camera:

- /camera/center/image_raw
- /camera/center/camera_info
- camera_center_optical_frame

Use the existing docking station marker configuration:

- Dictionary: DICT_4X4_50
- Marker ID: 0
- Physical marker size: 0.075 m
- Total visual size including white border: 0.09 m

Verify these parameters against the actual model.

Implement marker detection, corner extraction, camera calibration handling, marker-relative pose estimation, detection confidence, reprojection error checking and timestamp validation.

Publish detected marker pose and detection status using suitable ROS message types.

Provide an optional annotated camera image for debugging.

Verify the marker texture, rendering orientation, camera optical frame and actual marker dimensions in Gazebo.

Test detection from multiple distances, viewing angles and lighting conditions.

### Stage 4 — Autonomous docking

Create robo_docking with appropriate launch files, YAML configuration, executable installation and dependencies.

Evaluate whether the installed Nav2 docking framework is suitable before implementing a custom docking controller. Avoid duplicating existing supported Nav2 functionality unnecessarily.

Implement a configurable docking station registry containing station ID, approach pose, marker ID and final alignment parameters.

Implement docking as a cancelable ROS action with meaningful feedback.

The docking sequence must:

1. Navigate to a configured pre-docking approach pose using Nav2.
2. Stop and verify safe control handover.
3. Acquire the ArUco marker using the center camera.
4. Estimate relative position and orientation.
5. Correct lateral and angular alignment.
6. Execute a controlled low-speed final approach.
7. Stop at the configured docking pose.
8. Verify docking success using available sensor and pose information.

Route all docking movement through the existing docking/cmd_vel input of robo_control.

Never publish directly to the final cmd_vel topic.

Introduce explicit docking controller ownership and prevent simultaneous Nav2 and docking movement.

Maintain collision protection during the final approach. Do not disable obstacle detection globally to allow docking.

Handle marker loss, invalid pose estimates, blocked docking stations, timeouts, emergency stops, cancellation and localization failures.

Implement controlled undocking.

Do not represent proximity or marker detection alone as proof of physical charging contact.

### Stage 5 — Docking validation

Test docking from multiple starting positions and orientations.

Test marker loss, partial occlusion, incorrect marker ID, blocked approach path, cancellation, emergency stop and undocking.

Perform repeated docking trials and measure:

- Success rate.
- Final position error.
- Final orientation error.
- Docking duration.
- Minimum obstacle clearance.
- Collision count.

Do not modify the docking station geometry or camera mounting unless a measured issue requires it.

### Stage 6 — Website and RViz integration

Extend the existing dashboard with:

- Available docking station selection.
- Dock command.
- Undock command.
- Cancel docking.
- Docking progress.
- Marker detection status.
- Docking alignment status.
- Live center camera visualization.
- Docking failure reasons.

Add appropriate RViz visualization for detected marker pose, approach pose and final docking target.

Preserve existing website functionality, MuJoCo simulation and restricted rosbridge permissions.

### Stage 7 — Line-following preparation

Inspect the existing downward-facing IR camera and determine whether its resolution and field of view are adequate for precision line following.

Implement configurable line detection inside robo_perception, including line position, lateral error, heading error and detection confidence.

Keep active line-following motion control optional until perception is validated. Any future line-following controller must use the centralized robot control pipeline.

### Final requirements

- Preserve existing package responsibilities.
- Do not create unnecessary empty packages.
- Keep perception algorithms in robo_perception.
- Keep docking behaviour in robo_docking.
- Keep shared safety, command arbitration and lift control in robo_control.
- Keep Gazebo models and docking station geometry in robo_gazebo.
- Keep launch orchestration in robo_bringup.
- Build and test after each stage.
- Update README.md, CHANGELOG.md, commands.md, architecture documentation and task_checklist.md.
- Record actual test results and explicitly identify unverified functionality.
- Continue automatically through all stages whose prerequisites are satisfied.

Do not implement physical charging electronics, battery management, fleet management or physical hardware drivers yet.

Begin with the safety corrections and complete autonomous navigation validation before proceeding with autonomous docking.