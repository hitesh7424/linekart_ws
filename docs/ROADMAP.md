# Roadmap

## Multi-Robot Workspace Expansion (`src/robots/`)

`src/robots/` is structured to support additional robot platforms alongside `robo_diff` while sharing `src/common/robo_bringup` and `src/common/robo_gazebo`:

- **`robo_mecc`** (`src/robots/robo_mecc/`): Mecanum-drive mobile robot packages (`robo_mecc_description`, `robo_mecc_control`, `robo_mecc_perception`, `robo_mecc_localization`, `robo_mecc_mapping`, `robo_mecc_navigation`, `robo_mecc_docking`, `robo_mecc_teleop`, `robo_mecc_web_bridge`).
- **`robo_arm`** (`src/robots/robo_arm/`): Robotic manipulator packages (`robo_arm_description`, `robo_arm_control`, `robo_arm_moveit_config`, `robo_arm_perception`, `robo_arm_teleop`).
- **`robo_drone`** (`src/robots/robo_drone/`): Aerial robot packages (`robo_drone_description`, `robo_drone_control`, `robo_drone_perception`, `robo_drone_localization`, `robo_drone_navigation`, `robo_drone_teleop`).

## Diff-Drive (`robo_diff`) Next Steps

- **Physical hardware integration (`mode:=hardware`):** Motor driver, encoder, IMU, LiDAR, and camera hardware interfaces behind `SafetyController`'s `cmd_vel` / `top_plate/position` contract.
- **Line-following motion controller:** Optional low-speed (`≤ 0.15 m/s`) controller consuming `line_detector.py` lateral/heading error outputs.
- **Expanded Nav2 & docking stress testing:** Automated regression coverage for dynamic obstacles, narrow passages, partial ArUco occlusion, and varied lighting.
