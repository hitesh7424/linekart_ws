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

## Model

Edit `../src/linekart/urdf/linekart.urdf.xacro` while `npm run dev` is running. The browser automatically reloads after a save, including changes to files referenced by Xacro includes. No colcon build is required. Reloading resets the camera and the simulation. Files in `dist/` are snapshots.

`description.mjs` runs the ROS Xacro executable and passes the expanded URDF to the viewer. The download link preserves the original source. The explorer reads box, cylinder and sphere visuals, material colors, link poses and visual origins. A link with several visuals appears as one component. Frames without visuals still contribute to transforms. New visual links receive a label and description from the model. Custom names, descriptions and exploded offsets live in `model.js`.

## Simulation worlds

Live Simulation discovers `.sdf` and `.world` files directly in `../src/linekart/worlds/`. The selector uses filenames because both existing files declare the same world name. The default is `line_follower.sdf`. Changing worlds stops the simulation, resets the robot and clears the readouts. Rebuild for static and offline use after editing or adding files.

`worlds.js` reads self-contained SDF worlds with static planes and boxes, model/link/shape poses, diffuse colours, sliding friction and a physics timestep. Visuals go to Three.js and collision surfaces go to MuJoCo. Use a level spawn area at the origin. Gazebo plugins, external includes, named pose frames and dynamic objects are outside the browser simulation.

## Simulation assumptions

`simulation.js` builds MJCF from the expanded URDF masses, visual dimensions, wheel axes and placements. MuJoCo computes inertia from the uniform solid shapes and masses. It combines the fixed chassis and caster components into one body. Custom URDF inertia tensors and centre-of-mass offsets are not imported. The simulation assumes the existing five physical link names and shapes. New visual links require separate physics definitions to affect the simulation. The fixed caster ball slides with low friction.

The controller steers from the simulated axle pose along the ordered visual box strips in the `line_track` model. The strips form a closed loop starting along +X. The map uses the same path. Without a track the wheels drive straight. The velocity actuators use a simulated torque limit of 0.35 N·m per wheel for the bridge. There is no line sensor input, ROS graph connection or hardware interface. Both supplied worlds use a 1 ms timestep.

## Vercel hosting

The GitHub integration can use `website/` as its root directory with the Vite preset. Enable access to files outside the root directory so that Vite can read `src/linekart/urdf/` and `src/linekart/worlds/`. The repository root also works with the Other preset. Both configurations run `npm run build:vercel` in `website/`.

The build installs Xacro into an isolated Python environment and expands the robot model from that commit. Only the static Vite output is published. The viewer and MuJoCo run in the browser. Push changes to the connected production branch to update the public model. Local edits only affect the development server until a new deployment is built.

For a CLI deployment, run these commands from the repository root and choose the intended Vercel account and project when prompted.

```sh
npx vercel login
npx vercel deploy --prod
```

To test the published site in Chrome, set `SITE_URL` to the deployment URL and run `npm --prefix website test -- --hosted`. Without `SITE_URL`, the same test serves the local static build.
