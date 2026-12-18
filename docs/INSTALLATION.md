# Installation & Build Guide

## Prerequisites

- **OS:** Ubuntu Linux (tested on ROS 2 **Lyrical**)
- **ROS 2:** ROS 2 Lyrical (`source /opt/ros/lyrical/setup.bash`)
- **Build tools:** `colcon`, `rosdep`, `xacro` (`/opt/ros/lyrical/bin/xacro`)
- **Simulation & Navigation:** Gazebo (`ros_gz_sim`, `ros_gz_bridge`), `robot_localization`, `slam_toolbox`, `nav2_*` (`navigation2`, `nav2_bringup`), `rosbridge_server`
- **Python packages:** `pyyaml`, `opencv-python` / `cv2` (with `cv2.aruco` for ArUco perception), `numpy`, `tkinter` (for `teach_pendant.py`)
- **Website (optional):** Node.js 24, `npm`, and Google Chrome / Chromium (for Playwright tests)

## 1. Clone and Inspect the Workspace

```bash
git clone https://github.com/hitesh7424/robo_ws.git ~/robo_ws
cd ~/robo_ws
colcon list --base-paths src
```

`colcon list` should discover all 11 ROS 2 packages across `src/common/` (`robo_bringup`, `robo_gazebo`) and `src/robots/robo_diff/` (`robo_diff_*`).

## 2. Install ROS Dependencies

On a fresh ROS 2 installation, initialize `rosdep` once, then install package dependencies:

```bash
sudo rosdep init   # skip if already initialized
rosdep update
source /opt/ros/lyrical/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

Ensure `ros-lyrical-rosbridge-server` is installed if you plan to use the web dashboard:

```bash
sudo apt install ros-lyrical-rosbridge-server
```

## 3. Build the ROS 2 Workspace

```bash
cd ~/robo_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
```

In every new terminal, source ROS 2 first and then `~/robo_ws/install/setup.bash`.

## 4. Verify the Build

Run the workspace integration suite:

```bash
colcon test --packages-select robo_bringup
colcon test-result --verbose
```

This verifies Python script compilation, YAML config parsing, Xacro/URDF expansion (with and without modular attachments), all 11 launch files, package dependency DAG acyclicity, and `SafetyController` runtime guards.

## 5. Website Setup (Optional)

```bash
cd ~/robo_ws/website
npm ci
npm run build
npm test
```

See [Web Dashboard](WEB_DASHBOARD.md) for local dev server, live ROS connection, and Cloudflare Tunnel setup.
