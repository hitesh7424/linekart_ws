# Robo Documentation

Technical documentation for the **Robo** ROS 2 Lyrical autonomous mobile robot workspace (`robo_ws`).

## Documentation Index

| Document | Scope |
| :--- | :--- |
| [Installation](INSTALLATION.md) | System prerequisites, ROS 2 & Node.js dependencies, `colcon` build, and initial verification |
| [Architecture](ARCHITECTURE.md) | Repository layout (`src/common/`, `src/robots/`), 11 ROS 2 packages, TF tree, and topic/action inventory |
| [Usage](USAGE.md) | `robo_bringup` launch modes, runtime arguments, modular attachments, namespaces, SLAM, and Nav2 |
| [Web Dashboard](WEB_DASHBOARD.md) | 3D CAD Explorer, browser MuJoCo simulation, live ROS dashboard, rosbridge, Cloudflare Access, and Vercel deploy |
| [Safety](SAFETY.md) | `SafetyController` state machine, priority arbitration, watchdogs, obstacle stop, and lift interlocks |
| [Docking](DOCKING.md) | ArUco perception (`robo_diff_perception`), 8-step docking sequence (`robo_diff_docking`), and station registry |
| [Validation](VALIDATION.md) | Automated integration/Playwright test results and recorded headless Gazebo metrics |
| [Troubleshooting](TROUBLESHOOTING.md) | Common build, Gazebo, TF, Nav2, docking, and web bridge issues |
| [Roadmap](ROADMAP.md) | Planned robot platforms (`robo_mecc`, `robo_mani`, `robo_dron`), line-following, and hardware integration |

## Additional References

- [Root Showcase README](../README.md) — Project overview and highlights
- [Command Reference](../commands.md) — Quick-copy build, launch, and CLI snippets
- [Changelog](../CHANGELOG.md) — Chronological engineering history
- [Website README](../website/README.md) — Website-specific run and Cloudflare Tunnel notes
