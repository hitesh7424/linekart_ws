# Robo website

The explorer loads the current `diff_robo_description` Xacro and STL meshes directly from the ROS workspace. Inspect individual components, view the exploded assembly, or use **Live Simulation** to drive the robot on an empty floor in MuJoCo. The browser physics uses primitive collision proxies and simulated stereo views.

## Run locally

Use Node.js 24 and Xacro. From the workspace root:

```bash
cd ~/robo_ws/website
npm ci
npm run dev -- --host 127.0.0.1 --port 5173
```

Open [Robo Explorer](http://127.0.0.1:5173/). Run `npm run build` for the static website and portable `dist/Robo.html`. The Vercel build uses Python Xacro without a ROS installation.

## Live Gazebo dashboard

Build the ROS packages after installing its dependencies, including `ros-lyrical-rosbridge-server`.

```bash
cd ~/robo_ws
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robo_bringup bringup.launch.py mode:=manual
```

In another terminal:

```bash
cd ~/robo_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch diff_robo_web_bridge web_control.launch.py
```

Open [Dashboard](http://127.0.0.1:5173/#dashboard) and connect to `ws://127.0.0.1:9090`. For a namespaced robot, launch both ROS commands with the same `robot_namespace:=robo1` argument and enter `robo1` in the dashboard.

The dashboard shows robot-relative LiDAR returns, the IR camera, odometry, velocity, top plate position, safety state and navigation map. Enable drive and hold a direction or WASD/arrow keys. Release to stop. **Stop** or **Escape** disarms drive. The centralized safety controller limits drive velocity, stops stale commands, and enforces lift and drive interlocks. Raise or lower the plate while stationary. The plate's travel is 0–45 mm.

The web bridge is localhost-only and exposes the relay command topics and telemetry. Use it with the Gazebo simulation.

## Remote dashboard over Cloudflare Tunnel

On the Robo simulation laptop, run the combined simulation and web-control launch:

```bash
cd ~/robo_ws
source /opt/ros/lyrical/setup.bash
source install/setup.bash
ros2 launch robo_bringup bringup.launch.py mode:=manual web_control:=true
```

The local user service `robo-bridge-tunnel.service` forwards the protected WebSocket at `bridge.hitesh.sbs` to port 9090 on loopback, and the `/login` and `/session` paths to the [account helper](access-session.py) on port 9091, managed by `robo-bridge-session.service`. Cloudflare Access validates the signed application token for both routes. The tunnel configuration and credentials live under `~/.cloudflared/` and should stay on the ROS host.

```bash
systemctl --user status robo-bridge-tunnel.service robo-bridge-session.service
systemctl --user start robo-bridge-session.service robo-bridge-tunnel.service
systemctl --user stop robo-bridge-tunnel.service robo-bridge-session.service
```

On an authorized device, open [Robo Dashboard](https://robo.hitesh.sbs/#dashboard) and sign in. The protected login route returns to the dashboard, which displays the account email and connects using `wss://bridge.hitesh.sbs`. Home and the browser simulation remain public. Signing out disconnects the dashboard and opens the Cloudflare session logout page. Google sign-in requires the Google identity provider to be enabled for the Robo Bridge application in the Cloudflare account.

The Robo laptop, simulation, relay and tunnel service must be running to receive telemetry and drive commands.

## Verification

Run `npm test` after building, or `npm test -- --dev` to exercise the development server and portable build. Tests use mocked ROS WebSocket messages. Set `CHROME_PATH` if Chrome is installed somewhere other than `/usr/bin/google-chrome`.

## Redesigned workspaces

The public overview uses the current CAD assembly and CAD-derived static previews (`robo-*.png`). The interactive model is loaded on demand, with the Xacro visual materials and separate URDF collision geometry. Use `#explorer` for the grouped part hierarchy, engineering overlays and continuous exploded view, and `#simulation` for the independent browser MuJoCo workspace. The portable HTML build remains supported.

The live dashboard uses `#dashboard` and its `navigation`, `manual`, `sensors`, `cameras`, `docking`, `diagnostics` and `settings` subroutes. The connection drawer retains the local endpoint and namespace fields and the fixed authenticated remote endpoint. The dashboard keeps its software E-stop available in all subsections; safety feedback is received from the existing centralized controller. Navigation and docking action completion is displayed from correlated rosbridge action results.

### Live cameras

Open `#dashboard/cameras` after connecting to ROS. Choose a single live stream or the multi-camera grid. Available sources are `/camera/center/image_raw`, `/camera/left/image_raw`, `/camera/right/image_raw`, `/camera/depth/image_raw`, `/ir_sensor/image_raw` and `/perception/aruco/debug_image`. The docking workspace displays the center camera and optional ArUco debug stream. The sensor workspace displays the IR view, LiDAR and measured odometry/IMU values. The bridge allowlist includes these image and IMU topics. Camera subscriptions are limited to the current workspace and throttled to reduce raw image traffic.

Run the relevant ROS bringup preset with `web_control:=true`. For optional stereo depth, include `stereo_depth:=true`. The center camera and stereo/IR publishers originate in Gazebo in the current simulated setup. The website displays waiting, unavailable, stale or disconnected states when a stream is missing, and reports actual received frame resolution and rate. Charging/contact confirmation and additional MuJoCo environments require backend support.

See [the redesign checklist](REDESIGN_CHECKLIST.md) for implementation and validation status.
