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

Open **Dashboard** or append `#dashboard` to the site URL. Local demo mode uses sample data and moves the selected marker in the browser. It sends no ROS commands. The map is a schematic of `factory_dual_lane.sdf` and transforms local wheel odometry using the four dock poses from `gazebo.launch.py`. Update `fleet.js` when changing the fleet or spawn poses. It does not perform localization or obstacle detection.

For the ROS 2 Lyrical simulation, install `ros-lyrical-rosbridge-suite` and the workspace's Gazebo dependencies. Build from the workspace root with `colcon build --base-paths src --packages-select linekart`. Source ROS 2 and `install/setup.bash` in three terminals and run one command in each.

```sh
ros2 launch linekart gazebo.launch.py
ros2 launch linekart line_follower.launch.py
ros2 launch rosbridge_server rosbridge_websocket_launch.xml address:=127.0.0.1
```

Connect to `ws://127.0.0.1:9090` from the same computer. For a phone or tablet, serve the built `dist/` over a trusted private network and use a secured bridge reachable from the device. For example, on an isolated test LAN, replace the loopback address in the launch command with the ROS host's private interface address and enter that same host in the dashboard. HTTPS pages require `wss://`. Use an authenticated proxy or VPN and restrict the bridge to the required topics and clients. Never expose an unrestricted bridge to the internet. The operator identifier coordinates tabs and provides no authentication.

Select LK01–LK04, set drive and turn speeds, then enable **Manual control**. The controller cancels the current route and ignores new goals while under manual control. Hold a direction on the pad or use WASD or the arrow keys. Release to request zero velocity. Space while driving or Escape requests a stop for the selected robot. **Stop all robots** requests a stop from all four controllers. Changing robots, leaving the dashboard, or losing focus releases the manual session. Automatic routing, including low-battery return, stays on hold after manual operation or a pendant stop until the controller accepts a new explicit goal.

Each namespace supplies `odom` (Odometry), `battery_state` (BatteryState), and `pendant/state` (String). The browser sends JSON in `pendant/command` (String) exclusively to the updated line follower. Keep it as the only publisher to the robot's `cmd_vel`. The browser waits for an owner acknowledgement, then sends 10 Hz velocity requests echoing the controller's monotonic tick. The controller checks expiry every 100 ms, with a 450 ms command and odometry timeout. These are initial simulation settings. A stalled controller or failed transport can prevent a zero command from reaching a drive. Hardware requires an independent stop and a driver-side command timeout.

Run `python3 -m pytest -q test/test_pendant.py` from `src/linekart/` for controller tests. The website suite intercepts WebSocket traffic and never drives the ROS fleet.

## Model

Edit `../src/linekart/urdf/linekart.urdf.xacro` while `npm run dev` is running. The browser automatically reloads after a save, including changes to files referenced by Xacro includes. No colcon build is required. Reloading resets the camera and the simulation. Files in `dist/` are snapshots.

`description.mjs` runs the ROS Xacro executable and passes the expanded URDF to the viewer. The download link preserves the original source. The explorer reads box, cylinder and sphere visuals, material colors, link poses and visual origins. A link with several visuals appears as one component. Frames without visuals still contribute to transforms. New visual links receive a label and description from the model. Custom names, descriptions and exploded offsets live in `model.js`.

## Simulation worlds

Live Simulation discovers `.sdf` and `.world` files directly in `../src/linekart/worlds/`. The selector uses filenames because both existing files declare the same world name. The default is `line_follower.sdf`. Changing worlds stops the simulation, resets the robot and clears the readouts. Rebuild for static and offline use after editing or adding files.

`worlds.js` reads self-contained SDF worlds with static planes and boxes, model/link/shape poses, diffuse colours, sliding friction and a physics timestep. Visuals go to Three.js and collision surfaces go to MuJoCo. Use a level spawn area at the origin. Gazebo plugins, external includes, named pose frames and dynamic objects are outside the browser simulation.

## Simulation assumptions

`simulation.js` builds MJCF from the expanded URDF masses, visual dimensions, wheel axes and placements. MuJoCo computes inertia from the uniform solid shapes and masses. It combines the fixed chassis and caster components into one body. Custom URDF inertia tensors and centre-of-mass offsets are not imported. The simulation assumes the existing five physical link names and shapes. New visual links require separate physics definitions to affect the simulation. The fixed caster ball slides with low friction.

## Camera and line following

Live Simulation starts in Orbit. Normal shows the simulated front camera. Debug marks the region of interest, image centre, detected centroid, and commanded linear and angular speeds in m/s and rad/s. All views use the same camera frames to drive the robot.

`camera.js` uses the camera mount, image dimensions, horizontal field of view, clipping planes and update rate from the expanded Xacro. It renders the SDF visuals from the moving robot at 30 Hz of simulation time. The camera reads pixels directly in the browser, so Gazebo lighting and ROS image compression may produce different results.

`line-follower.js` ports the image processing and PID control from `../src/linekart/linekart/control/line_follower.py`. OpenCV.js converts the cropped image to grayscale, blurs, thresholds, opens and closes the mask, then finds the largest qualifying external contour. The centroid error controls steering and speed. The map is for display only. Losing the line triggers a timed search in the last known direction when available. The robot stays stopped on the empty world.

The Vite plugin reads `../src/linekart/configs/line_follower.yaml` for the gains, detection parameters and velocity limits. The max speed slider overrides the configured maximum for the session. Changes to the Python algorithm need corresponding changes to the browser port. No ROS node or hardware is connected. The simulated velocity actuators have a torque limit of 0.35 N·m per wheel. Both provided worlds use a 1 ms timestep.

## Vercel hosting

The GitHub integration can use `website/` as its root directory with the Vite preset. Enable access to files outside the root directory so that Vite can read `src/linekart/urdf/`, `src/linekart/worlds/` and `src/linekart/configs/line_follower.yaml`. The repository root also works with the Other preset. Both configurations run `npm run build:vercel` in `website/`.

The build installs Xacro into an isolated Python environment and expands the robot model from that commit. Only the static Vite output is published. The viewer and MuJoCo run in the browser. Push changes to the connected production branch to update the public model. Local edits only affect the development server until a new deployment is built.

For a CLI deployment, run these commands from the repository root and choose the intended Vercel account and project when prompted.

```sh
npx vercel login
npx vercel deploy --prod
```

To test the published site in Chrome, set `SITE_URL` to the deployment URL and run `npm --prefix website test -- --hosted`. Without `SITE_URL`, the same test serves the local static build.
