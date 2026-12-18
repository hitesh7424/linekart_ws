# Robo website redesign checklist

Implementation follows the approved product, engineering workspace and robot control station design. Existing ROS functionality and portable distribution are retained. Checkboxes represent implementation; verification and backend-dependent work are recorded separately.

## Foundation and public presentation
- [ ] Shared colour, typography, spacing, accessible component and light-theme system
- [ ] Six primary routes, compatibility with existing links, compact workspace navigation
- [ ] Product landing hero using actual URDF/CAD assembly, responsive layout and static fallback
- [ ] Product story: assembly, mechanical architecture, exploded assembly, drive, perception, localization, navigation, lift, ROS architecture, specifications, documentation and GitHub
- [ ] Accessible scroll-based model transitions and reduced-motion handling
- [ ] About and searchable documentation, code copy and contents navigation

## Engineering workspaces
- [ ] Explorer: full-height viewport, searchable grouped hierarchy, independent collapsible inspector
- [ ] Explode slider, selection highlighting, isolate, visibility, transparency and restore
- [ ] Camera presets, orientation gizmo, fit, measurement, collision, joint and sensor FOV overlays
- [ ] Simulation: compact play/pause/reset, empty world configuration, drive, lift, camera views and telemetry
- [ ] Preserve CAD metadata, downloads, keyboard and touch input, portable build

## Robot control workspace
- [ ] Persistent status and emergency stop, section navigation, health and event strip, connection drawer
- [ ] Overview, Navigation, Manual driving, Sensors, Cameras, Docking, Diagnostics, Settings
- [ ] Navigation: metric map, footprint, pose, layers, paths, LiDAR, pan/zoom/recenter, goal heading, progress and cancellation
- [ ] Distinct connection and operating states, actionable stale/unavailable handling, action acknowledgement
- [ ] Manual drive and lift with existing motion interlocks and disarming behaviour
- [ ] Camera: single/grid layouts, center/stereo/depth/IR, freshness and encoding handling
- [ ] Sensors: LiDAR, IMU, raw and EKF odometry, IR, and available data sources
- [ ] Docking: station, camera, ArUco visualization, bearing/lateral/distance, sequence, dock/undock/cancel, faults
- [ ] Expose only required ROS bridge interfaces; indicate backend/hardware-dependent capabilities transparently
- [ ] Preserve remote account gate, local/remote endpoint, namespace, reconnect, sign-out and session handling

## Responsive, performance, accessibility
- [ ] Desktop visualization-first layout, tablet collapsible rails, mobile bottom navigation/sheets and permanent emergency control
- [ ] Progressive model loading, lazy physics, idle rendering, mobile GPU quality, camera subscription budget, reconnection
- [ ] Focus indicators, keyboard controls, accessible labels, colour contrast, reduced motion, touch targets

## Verification and delivery
- [ ] Build website and portable HTML; run relevant browser and ROS integration checks
- [ ] Record actual results and remaining runtime/hardware limitations
- [ ] Update root README and component documentation
- [ ] Commit and push authorized changes to Git

## Backend-dependent features
- Additional browser physics environments, charging/contact and physical hardware health require corresponding implementations. Display only available runtime data.
