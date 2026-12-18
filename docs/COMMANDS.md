# Historical LineKart Commands (Archived)

> **Historical notice:** This file documents the retired `linekart` / `linecart_gazebo` prototype packages and is kept for reference only. For current Robo simulation and navigation commands, see [../commands.md](../commands.md).

## ROS2

### package creation

```bash
ros2 pkg create --build-type ament_python --license Apache-2.0 linekart
ros2 pkg create --build-type ament_python --license Apache-2.0 linecart_gazebo
```

### package buiding

```bash
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
```
