# LineCart explorer

Open `dist/LineCart.html` directly in a WebGL 2 browser. The file includes the model, fonts and MuJoCo WebAssembly runtime and can be copied to another laptop. Opening `website/index.html` from disk forwards to that build.

## Development

Run these commands from `website/` with Node.js 24, npm and ROS 2 Lyrical.

```sh
source /opt/ros/lyrical/setup.bash
npm ci
npm run dev
```

Use the local URL printed by Vite. For a static web server or a fresh portable copy, run `npm run build`. Serve `dist/` over HTTP for the split build, which loads MuJoCo only when you open Live Simulation. Rebuild after changing the Xacro to update both copies.

Run `npm test` after building. The browser test uses Chrome at `/usr/bin/google-chrome`. Set `CHROME_PATH` to use a different Chromium executable. Pass `npm test -- --dev` to test the development server and portable file.

## Fleet dashboard

Open **Dashboard** or append `#dashboard` to the site URL. The dashboard connects automatically to `ws://rusky.local:9090` or the last successful bridge address saved in this browser. Addresses containing a query string are never saved. If the connection drops, the dashboard retries after 1, 2, 4, 8, 16 and then 30 seconds between attempts. Reconnecting restores subscriptions and leaves manual control off. It never replays drive commands.

Use **Disconnect**, **Cancel retry** or **Local demo** to stop connection attempts. Local demo mode moves sample vehicles in the browser and sends no ROS commands.

Drag the map to pan. Scroll over a location or pinch to zoom in and out. Select a robot on the map or in the fleet list, then use **Follow** to track it. Dragging or zooming with the pointer leaves Follow mode. **Fit map** restores the full world. **Expand map** releases manual control and keeps the fleet stop, selected robot telemetry and route planner available. The layers menu toggles the grid, labels, recent motion trails and other robots’ planned routes. Dotted trails record positions seen in the browser. A moving dashed line indicates a route preview.

Gazebo publishes `/<id>/odom` in the `map` frame. The dashboard uses that position and heading directly. The map origin is at SVG (340, 160), with 40 units per metre, +X right and +Y up. For legacy `odom` or `<id>/odom` frames only, the browser applies the dock pose in `fleet.js` from `gazebo.launch.py`. Missing and unsupported frame IDs do not refresh the display. The dashboard does not perform localization or obstacle detection.

For the ROS 2 Lyrical simulation, install `ros-lyrical-rosbridge-suite` and the workspace's Gazebo dependencies. Build from the workspace root with `colcon build --base-paths src --packages-select linekart`. Source ROS 2 and `install/setup.bash`, then run the combined launch once. It starts Gazebo, the line followers and rosbridge.

```sh
source install/setup.bash
ros2 launch linekart bringup.launch.py
```

The launch starts one robot by default. Append `num_bots:=4` for the full fleet.

Use the same trusted network as the ROS host. The default bridge uses plain WebSockets. In a browser supporting [Local Network Access](https://developer.chrome.com/docs/modern-web-guidance/guides/security/local-network-access), allow the dashboard to reach local devices if prompted. If mDNS is unavailable, substitute the ROS host's LAN IP. If your browser blocks this connection from HTTPS, open the portable build or serve `dist/` locally. For a secure WebSocket connection, enter the `wss://` address of a TLS-enabled bridge or proxy.

Use an authenticated proxy or VPN and restrict the bridge to the required topics and clients. Never expose an unrestricted bridge to the internet. The operator identifier coordinates tabs and provides no authentication.

### Choosing a dashboard world

Both `bringup.launch.py` and `gazebo.launch.py` use the same `world` argument for Gazebo and the `dashboard_world` publisher. After rebuilding, source the workspace and restart the launch once. To load a different file, supply its absolute path.

```sh
ros2 launch linekart bringup.launch.py world:="$PWD/src/linekart/worlds/factory_dual_lane.sdf"
```

The map header shows **ROS** when the browser receives the launch snapshot on `/linekart/world`. Allow this topic through any bridge allowlist. It uses a reliable, transient-local `std_msgs/msg/String` with a JSON filename and filtered SDF geometry. Reconnecting retrieves the snapshot even if the site was built before the world existed. Editing the file on disk does not update a running Gazebo scene. Restart the launch with the updated file, rebuilding first if using an installed copy.

The dashboard automatically selects the published world. If the distance mapper publishes an occupancy grid on `/map`, the dashboard draws it over the world or uses it alone while waiting for the world. Toggle **Sensor map** in the layers menu to hide or show the grid.

In the local demo or on an older bridge, use the picker above the map. **Open local SDF…** reads a `.world` or `.sdf` file in the browser without uploading it. A selection in Live Simulation also sets the next local dashboard preview. Switching the displayed world clears the preview and trails and releases manual drive. This does not change Gazebo or cancel a running ROS route.

The dashboard draws self-contained worlds with boxes, upright cylinders and spheres. It composes model, link and visual poses and uses collision geometry for links without visuals. Ground planes supply no map boundary. External includes, meshes, named pose frames and objects moved after launch are unsupported. Robot positions update independently from odometry.

### Autonomous travel

The fleet controller uses the directed graph in `factory.py`. The dashboard enables route planning only when its graph edges fit the world’s guide strips. Other worlds support monitoring and manual controls. Switching files alone does not adapt the controller’s spawn positions, station assignments or automatic dispatch.

Select a robot and leave manual control off. Tap a map location or choose one of the 12 stations. The dashed route previews the directed lane network. Points within one metre of a station resolve to that station. Other points resolve to the nearest graph node. Check the pin and robot ID, then press **Send** or **Reroute**. The local demo animates the route without ROS. In live mode, the dashboard waits for the controller’s reported goal and displays its published plan when available. An unconfirmed request may still have reached the controller.

Switching robots or closing the page does not cancel autonomous travel. **Cancel route** uses the pendant stop for the selected robot. With automatic dispatch enabled, the controller can assign another task after arrival. This dashboard does not coordinate right of way between robots.

With manual control off, **Return home** sends the selected robot to its configured charging station. It requires a matching lane graph and current robot telemetry. The updated controller accepts `return_home` on its goal topic and keeps automatic dispatch paused after arrival until you assign a new task.

Vite reads the station list and shortest paths from `src/linekart/linekart/control/factory.py`, which is also imported by the line follower. Station requests use `/<id>/line_follower/goal` (String). For coordinate goals, `fleet.js` follows the RViz topic assignments in `line_follower.launch.py`. LK01 receives PoseStamped on `/goal_pose`, LK02 receives PointStamped on `/clicked_point`, and LK03 and LK04 receive PoseStamped on `/<id>/goal_pose`. The first two topics are global. Check for other subscribers before using this layout with another fleet. Each plan comes from `/<id>/line_follower/planned_path`.

### Manual control

Set linear speed from 0 to 5 m/s and angular speed from 0 to 5 rad/s. Drag either slider or type a value to two decimal places. The + and − buttons adjust the value by 0.1. The fleet launch sets `manual_max_linear_vel` and `manual_max_angular_vel` independently of autonomous speeds.

Select LK01–LK04, set drive and turn speeds, then enable **Manual control**. The controller cancels the current route and ignores new goals while under manual control. Hold a direction on the pad or use WASD or the arrow keys. Release to request zero velocity. Space while driving or Escape requests a stop for the selected robot. **Stop all robots** requests a stop from all four controllers. Changing robots, leaving the dashboard, or losing focus releases the manual session. Automatic routing, including low-battery return, stays on hold after manual operation or a pendant stop until the controller accepts a new explicit goal.

Each namespace supplies `odom` (Odometry), `battery_state` (BatteryState), and `pendant/state` (String). The browser sends JSON in `pendant/command` (String) exclusively to the updated line follower. Keep it as the only publisher to the robot's `cmd_vel`. The browser waits for an owner acknowledgement, then sends 10 Hz velocity requests echoing the controller's monotonic tick. The controller checks expiry every 100 ms, with a 450 ms command and odometry timeout. These are initial simulation settings. A stalled controller or failed transport can prevent a zero command from reaching a drive. Hardware requires an independent stop and a driver-side command timeout.

### Simulated failsafes

Open **Failsafes** and check the selected robot ID before choosing an event. The panel sends `estop`, `collision`, `line_lost`, `battery_down`, `battery_dead` or `clear` to `/<id>/safety_failsafe`. Emergency stop, collision and battery depletion cancel the route and manual session. **Clear faults** releases these simulated stops and restores the simulated battery level after a battery fault. Send a new goal or enable manual control to move again. These controls are for simulation only.

Run `python3 -m pytest -q test/test_pendant.py test/test_dashboard_world.py` from `src/linekart/` for controller and world tests. The website suite intercepts WebSocket traffic and never drives the ROS fleet.

## Model

Edit `../src/linekart/urdf/linekart.urdf.xacro` while `npm run dev` is running. The browser automatically reloads after a save, including changes to files referenced by Xacro includes. No colcon build is required. Reloading resets the camera and the simulation. Files in `dist/` are snapshots.

`description.mjs` runs the ROS Xacro executable and passes the expanded URDF to the viewer. The download link preserves the original source. The explorer reads box, cylinder and sphere visuals, material colors, link poses and visual origins. A link with several visuals appears as one component. Frames without visuals still contribute to transforms. New visual links receive a label and description from the model. Custom names, descriptions and exploded offsets live in `model.js`.

## Simulation worlds

Live Simulation discovers `.sdf` and `.world` files directly in `../src/linekart/worlds/`. The selector uses filenames because several files declare the same world name. The default is `line_follower.sdf`. Changing worlds stops the simulation, resets the robot and clears the readouts. Rebuild for static and offline use after editing or adding files.

`worlds.js` reads self-contained SDF worlds with static planes and boxes, model/link/shape poses, diffuse colours, sliding friction and a physics timestep. Visuals go to Three.js and collision surfaces go to MuJoCo. Use a level spawn area at the origin. Gazebo plugins, external includes, named pose frames and dynamic objects are outside the browser simulation.

## Simulation assumptions

`simulation.js` builds MJCF from the expanded URDF masses, visual dimensions, wheel axes and placements. MuJoCo computes inertia from the uniform solid shapes and masses. It combines the fixed chassis and caster components into one body. Custom URDF inertia tensors and centre-of-mass offsets are not imported. The simulation assumes the existing five physical link names and shapes. New visual links require separate physics definitions to affect the simulation. The fixed caster ball slides with low friction.

## Camera and line following

Live Simulation starts in Orbit. Normal shows the simulated front camera. Debug marks the region of interest, image centre, detected centroid, and commanded linear and angular speeds in m/s and rad/s. All views use the same camera frames to drive the robot.

`camera.js` uses the camera mount, image dimensions, horizontal field of view, clipping planes and update rate from the expanded Xacro. It renders the SDF visuals from the moving robot at 30 Hz of simulation time. The camera reads pixels directly in the browser, so Gazebo lighting and ROS image compression may produce different results.

`line-follower.js` ports the image processing and PID control from `../src/linekart/linekart/control/line_follower.py`. OpenCV.js converts the cropped image to grayscale, blurs, thresholds, opens and closes the mask, then finds the largest qualifying external contour. The centroid error controls steering and speed. The map is for display only. Losing the line triggers a timed search in the last known direction when available. The robot stays stopped on the empty world.

The Vite plugin reads `../src/linekart/configs/line_follower.yaml` for the gains, detection parameters and velocity limits. The max speed slider overrides the configured maximum for the session. Changes to the Python algorithm need corresponding changes to the browser port. No ROS node or hardware is connected. The simulated velocity actuators have a torque limit of 0.35 N·m per wheel. Both provided worlds use a 1 ms timestep.

## Vercel hosting

The GitHub integration can use `website/` as its root directory with the Vite preset. Enable access to files outside the root directory so that Vite can read `src/linekart/urdf/`, `src/linekart/worlds/`, `src/linekart/configs/line_follower.yaml` and `src/linekart/linekart/control/factory.py`. The repository root also works with the Other preset. Both configurations run `npm run build:vercel` in `website/`.

The build installs Xacro into an isolated Python environment and expands the robot model from that commit. Only the static Vite output is published. The viewer and MuJoCo run in the browser. Push changes to the connected production branch to update the public model. Local edits only affect the development server until a new deployment is built.

For a CLI deployment, run these commands from the repository root and choose the intended Vercel account and project when prompted.

```sh
npx vercel login
npx vercel deploy --prod
```

To test the published site in Chrome, set `SITE_URL` to the deployment URL and run `npm --prefix website test -- --hosted`. Without `SITE_URL`, the same test serves the local static build.
