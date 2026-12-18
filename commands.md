# Robo simulation commands

## Terminal 1 · Gazebo room

```bash
cd ~/robo_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select robo_description robo_gazebo robo_control robo_bringup
source install/setup.bash
ros2 launch robo_bringup bringup.launch.py sim:=true
```

Append `headless:=true` to run without the Gazebo window or `teach_pendant:=true` to use the desktop pendant. Use one manual controller at a time.

## Terminal 2 · Website ROS bridge

```bash
cd ~/robo_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch robo_control web_control.launch.py
```

## Terminal 3 · Website

```bash
cd ~/robo_ws/website
npm ci
npm run dev -- --host 127.0.0.1 --port 5173
```

Open [Robo Explorer](http://127.0.0.1:5173/) or [Dashboard](http://127.0.0.1:5173/#dashboard) and connect to `ws://127.0.0.1:9090`. Enable drive, then hold WASD, an arrow key, or a direction on the pad. Release to stop. Use the top plate buttons while stationary.

For namespaced simulation, append `robot_namespace:=robo1` to both ROS launch commands and enter `robo1` in the dashboard.

See the [website README](website/README.md) for portable builds and tests.
