# Roadmap

## Multi-Robot Workspace Expansion (`src/robots/`)

`src/robots/` is structured to support additional robot platforms alongside `robo_diff` while sharing `src/common/robo_bringup` and `src/common/robo_gazebo`:

- **`robo_mecc`** (`src/robots/robo_mecc/`): Mecanum-drive mobile robot packages (`robo_mecc_description`, `robo_mecc_control`, `robo_mecc_perception`, `robo_mecc_localization`, `robo_mecc_mapping`, `robo_mecc_navigation`, `robo_mecc_docking`, `robo_mecc_teleop`, `robo_mecc_web_bridge`).
- **`robo_mani`** (`src/robots/robo_mani/`): Robotic manipulator packages (`robo_mani_description`, `robo_mani_control`, `robo_mani_moveit_config`, `robo_mani_perception`, `robo_mani_teleop`).
- **`robo_dron`** (`src/robots/robo_dron/`): Aerial robot packages (`robo_dron_description`, `robo_dron_control`, `robo_dron_perception`, `robo_dron_localization`, `robo_dron_navigation`, `robo_dron_teleop`).

## Diff-Drive (`robo_diff`) Next Steps

- **Physical hardware integration (`mode:=hardware`):** Motor driver, encoder, IMU, LiDAR, and camera hardware interfaces behind `SafetyController`'s `cmd_vel` / `top_plate/position` contract.
- **Line-following motion controller:** Optional low-speed (`≤ 0.15 m/s`) controller consuming `line_detector.py` lateral/heading error outputs.
- **Expanded Nav2 & docking stress testing:** Automated regression coverage for dynamic obstacles, narrow passages, partial ArUco occlusion, and varied lighting.
