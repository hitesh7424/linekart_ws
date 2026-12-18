# Web Dashboard & Digital Twin

The `website/` application provides a 3D CAD Explorer, a browser-native MuJoCo physics simulation, and a live ROS 2 control dashboard, deployed at [https://robo.hitesh.sbs/](https://robo.hitesh.sbs/).

## Workspaces

| Route | Purpose | Backend Required |
| :--- | :--- | :--- |
| `#explorer` | Interactive 3D CAD assembly, part hierarchy, engineering overlays, exploded view | None (loads `robo_diff_description` Xacro + STL meshes) |
| `#simulation` | Browser-native MuJoCo physics simulation with primitive collision proxies & stereo views | None (`empty.sdf` + MuJoCo WASM) |
| `#dashboard` | Live ROS 2 telemetry, `navigation`, `manual`, `sensors`, `cameras`, `docking`, `diagnostics`, `settings` | `robo_diff_web_bridge` (`rosbridge_server`) |

## Local Development

Requires **Node.js 24** and **Xacro**:

```bash
cd ~/robo_ws/website
npm ci
npm run dev -- --host 127.0.0.1 --port 5173
```

Open `http://127.0.0.1:5173/`.

### Production & Portable Build

```bash
cd ~/robo_ws/website
npm run build
```

Generates static assets in `website/dist/` and a self-contained portable HTML file at `website/dist/Robo.html` (via `offline.mjs`).

## Connecting to Live ROS 2

1. Start the simulation (or combined launch with `web_control:=true`):
   ```bash
   ros2 launch robo_bringup bringup.launch.py mode:=manual web_control:=true
   ```
   Or launch `robo_diff_web_bridge` separately:
   ```bash
   ros2 launch robo_diff_web_bridge web_control.launch.py
   ```
2. Open `http://127.0.0.1:5173/#dashboard` and connect to `ws://127.0.0.1:9090` (enter `robot_namespace` if used).

`web_control.py` relays `web/drive` -> `web/cmd_vel` and `web/lift` -> `lift/command` through `SafetyController`, while `rosbridge_server` binds to localhost (`127.0.0.1:9090`) with an explicit topic/action allowlist.

## Remote Access & Deployment

- **Cloudflare Tunnel & Access:** Local systemd user services `robo-bridge-tunnel.service` (`wss://bridge.hitesh.sbs` -> `127.0.0.1:9090`) and `robo-bridge-session.service` (`access-session.py` on port `9091` for `/login` and `/session`) provide authenticated remote access.
- **Vercel Deployment:** `.vercelignore` ships only `vercel.json`, `website/`, `src/robots/robo_diff/robo_diff_description/{urdf,meshes}/`, and `src/common/robo_gazebo/worlds/empty.sdf`.
