# Commands used to make this possible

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
