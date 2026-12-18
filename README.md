
<div align="center">

# ROBO

### Autonomous Mobile Robot Platform

**Autonomous Navigation · Intelligent Perception · Web-Based Control**

A modular robotics platform integrating autonomous navigation,
sensor fusion, precision docking, digital simulation and
real-time browser-based control.

![ROS 2](https://img.shields.io/badge/ROS_2-Lyrical-22314E?style=for-the-badge&logo=ros)
![Gazebo](https://img.shields.io/badge/Gazebo-Simulation-F58113?style=for-the-badge)
![Nav2](https://img.shields.io/badge/Nav2-Navigation-2563EB?style=for-the-badge)
![Python](https://img.shields.io/badge/Python-3776AB?style=for-the-badge&logo=python&logoColor=white)
![MuJoCo](https://img.shields.io/badge/MuJoCo-Physics-009688?style=for-the-badge)

[Explore Live Project](https://robo.hitesh.sbs/) ·
[Documentation](docs/README.md) ·
[Getting Started](docs/INSTALLATION.md)

</div>

---

## Overview

ROBO is an integrated autonomous mobile robot platform built
on ROS 2, combining robotics software, physics-based simulation,
autonomous decision-making and interactive web technologies
within a unified system.

Designed with modularity, safety and extensibility at its core,
ROBO provides a simulation-validated foundation for future
physical robot deployment.

## Key Capabilities

| Capability | Technology |
| :--- | :--- |
| Autonomous Navigation | Nav2 path planning and control |
| Real-Time Mapping | SLAM and occupancy grids |
| Sensor Fusion | Extended Kalman Filter |
| Precision Docking | ArUco marker-based perception |
| Intelligent Safety | Centralized safety supervision |
| Remote Operation | Browser-based control dashboard |
| Digital Simulation | Gazebo and MuJoCo |
| Interactive CAD | Web-based 3D robot explorer |

## Engineering Highlights

- **11 modular ROS 2 packages** with separated subsystem responsibilities.
- **Unified robot bringup** for multiple operating modes.
- **Autonomous navigation and docking** with integrated perception.
- **Centralized safety architecture** with emergency-stop handling.
- **Interactive digital robot experience** accessible from a browser.
- **Hardware-oriented architecture** designed for future physical integration.

## Performance Highlights

| Metric | Recorded Result |
| :--- | :--- |
| Docking lateral error | ~12 mm |
| Docking orientation error | ~1.06° |
| ArUco reprojection error | 0.146–0.264 px |
| Emergency stop distance | 1.8–5.4 mm |
| EKF stationary drift | 0.000000 m |

> Results are from documented simulation trials.
> See [Validation](docs/VALIDATION.md) for test context.

## Experience ROBO

Explore the robot directly from your browser.

| Experience | Access |
| :--- | :--- |
| Interactive 3D Robot | [CAD Explorer](https://robo.hitesh.sbs/#explorer) |
| Physics Simulation | [MuJoCo Simulation](https://robo.hitesh.sbs/#simulation) |
| Robot Control | [Dashboard](https://robo.hitesh.sbs/#dashboard) |

The control dashboard requires authorized access.

## System Architecture

```mermaid
flowchart LR
    A[Sensors] --> B[Perception]
    A --> C[Sensor Fusion]
    B --> D[Navigation & Docking]
    C --> D
    E[Web Dashboard] --> F[Safety Supervisor]
    D --> F
    F --> G[Robot Control]
    G --> H[Simulation / Hardware Interface]
```

## Documentation

| Document | Description |
| :--- | :--- |
| [Installation](docs/INSTALLATION.md) | Environment setup |
| [Architecture](docs/ARCHITECTURE.md) | System design |
| [Usage](docs/USAGE.md) | Robot operation |
| [Web Dashboard](docs/WEB_DASHBOARD.md) | Browser integration |
| [Safety](docs/SAFETY.md) | Safety mechanisms |
| [Docking](docs/DOCKING.md) | Autonomous docking |
| [Validation](docs/VALIDATION.md) | Engineering results |
| [Troubleshooting](docs/TROUBLESHOOTING.md) | Common issues & fixes |
| [Roadmap](docs/ROADMAP.md) | Future development |

---

<div align="center">

### Built at the intersection of Robotics, Automation and Software Engineering.

Developed by [Hitesh](https://github.com/hitesh7424)

⭐ Star this repository if you find the project interesting.

</div>
