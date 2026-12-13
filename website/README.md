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

## Simulation assumptions

`simulation.js` builds MJCF from the expanded URDF masses, visual dimensions, wheel axes and placements. MuJoCo computes inertia from the uniform solid shapes and masses. It combines the fixed chassis and caster components into one body. Custom URDF inertia tensors and centre-of-mass offsets are not imported. The simulation assumes the existing five physical link names and shapes. New visual links require separate physics definitions to affect the simulation. The fixed caster ball slides with low friction.

The controller uses the simulated axle pose to steer around an ellipse. It has no line sensor input, ROS graph connection or hardware interface. The readouts come from MuJoCo state at a 2 ms physics timestep.
