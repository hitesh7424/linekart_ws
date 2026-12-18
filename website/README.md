# Robo website

The explorer loads the current `robo_bot` Xacro and STL meshes directly from the ROS workspace. Inspect individual components, view the exploded assembly, or use **Live Simulation** to drive the robot on an empty floor in MuJoCo. The browser physics uses primitive collision proxies and simulated stereo views.

## Run locally

Use Node.js 24 and Xacro. From the workspace root:

```bash
cd ~/robo_ws/website
npm ci
npm run dev -- --host 127.0.0.1 --port 5173
```

Open [Robo Explorer](http://127.0.0.1:5173/). Run `npm run build` for the static website and portable `dist/Robo.html`. The Vercel build uses Python Xacro without a ROS installation.

## Live Gazebo dashboard

Build the ROS package after installing its dependencies, including `ros-lyrical-rosbridge-server`.

```bash
cd ~/robo_ws
source /opt/ros/lyrical/setup.bash
colcon build --packages-select robo_bot
source install/setup.bash
ros2 launch robo_bot bringup.launch.py sim:=true
```

In another terminal:

```bash
cd ~/robo_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch robo_bot web_control.launch.py
```

Open [Dashboard](http://127.0.0.1:5173/#dashboard) and connect to `ws://127.0.0.1:9090`. For a namespaced robot, launch both ROS commands with the same `robot_namespace:=robo1` argument and enter `robo1` in the dashboard.

The dashboard shows robot-relative LiDAR returns, minimum LiDAR and IR range, odometry, velocity and the top plate position. Enable drive and hold a direction or WASD/arrow keys. Release to stop. **Stop** or **Escape** disarms drive. The relay limits linear speed to 0.33 m/s and angular speed to 2 rad/s, stops after 350 ms without drive commands (checked at 10 Hz), and requires fresh odometry. Raise or lower the plate while stationary. The plate's travel is 0–45 mm.

The web bridge is localhost-only and exposes the relay command topics and telemetry. Use it with the Gazebo simulation.

## Verification

Run `npm test` after building, or `npm test -- --dev` to exercise the development server and portable build. Tests use mocked ROS WebSocket messages. Set `CHROME_PATH` if Chrome is installed somewhere other than `/usr/bin/google-chrome`.
