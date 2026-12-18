# Safety Architecture

`SafetyController` (`src/robots/robo_diff/robo_diff_control/scripts/safety_controller.py`, configured via `config/control.yaml`) is the **sole publisher** of `/cmd_vel` and `/top_plate/position` (relative to `robot_namespace`). All manual, web, docking, and Nav2 velocity commands are arbitrated through it.

## Operating State Machine

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> MANUAL: Fresh odom & joints (unless IDLE requested)
    MANUAL --> AUTONOMOUS: mode_request + healthy scan/imu/localization
    AUTONOMOUS --> MANUAL: mode_request or manual override
    MANUAL --> IDLE: mode_request(IDLE)
    AUTONOMOUS --> IDLE: mode_request(IDLE)
    IDLE --> ESTOP: control/estop = true
    MANUAL --> ESTOP: control/estop = true
    AUTONOMOUS --> ESTOP: control/estop = true
    IDLE --> FAULT: Sensor timeout or lift fault
    MANUAL --> FAULT: Sensor timeout or lift fault
    AUTONOMOUS --> FAULT: Sensor timeout or lift fault
    ESTOP --> MANUAL: control/estop = false + reset service
    FAULT --> MANUAL: control/fault_reset (when sensors healthy)
```

- **`IDLE`**: Motion disabled; persists when explicitly requested via `control/mode_request`.
- **`MANUAL`**: Operator-controlled movement via `teleop/cmd_vel`, `web/cmd_vel`, or `joy/cmd_vel`.
- **`AUTONOMOUS`**: Nav2 (`nav/cmd_vel`) and docking (`docking/cmd_vel`) enabled only when `odom`, `joints`, `scan`, `imu/data`, and `odometry/filtered` are fresh.
- **`ESTOP`**: Latched software emergency stop. Publishes zero `Twist` and rejects commands until cleared.
- **`FAULT`**: Latched fault state triggered by required sensor timeouts or lift motion timeout. Stale command buffering is blocked during `IDLE`, `ESTOP`, and `FAULT`.

## Velocity Arbitration & Limits

| Input Topic | Source | Priority | Timeout |
| :--- | :--- | :---: | :---: |
| `teleop/cmd_vel` | Desktop teach pendant | 100 | 0.35 s |
| `web/cmd_vel` | Web dashboard relay | 90 | 0.35 s |
| `joy/cmd_vel` | Joystick teleop | 80 | 0.35 s |
| `docking/cmd_vel` | `docking_server` | 60 | 0.50 s |
| `nav/cmd_vel` | Nav2 `collision_monitor` | 50 | 0.50 s |

Configured limits in `control.yaml` (`control_rate_hz: 20.0`, steady-clock timer):

- **Linear velocity:** `0.33 m/s` max (`max_linear_accel: 1.0 m/s²`)
- **Angular velocity:** `2.0 rad/s` max (`max_angular_accel: 2.0 rad/s²`)
- **Manual obstacle stop:** Forward motion blocked when `/scan` reports an obstacle within `0.23 m` (rotation in place remains allowed)
- **Top plate lift:** Clamped to `0.0–0.045 m` (`45 mm`), with drive/lift interlocks and `5.0 s` motion timeout
- **Process-exit watchdog:** `control.launch.py` registers an `OnProcessExit` handler to publish a zero `Twist` if `safety_controller` terminates

> **Note:** These are software safety mechanisms validated in simulation. They are not a substitute for certified hardware safety systems.
