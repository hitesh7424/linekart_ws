#!/usr/bin/env python3
"""Centralized command arbitration, operating modes, safety interlocks, and lift control."""

import json
import math
import signal
import time
from enum import Enum

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import SetBool, Trigger


class OperatingMode(str, Enum):
    IDLE = 'IDLE'
    MANUAL = 'MANUAL'
    AUTONOMOUS = 'AUTONOMOUS'
    ESTOP = 'ESTOP'
    FAULT = 'FAULT'


class SafetyController(Node):
    def __init__(self):
        super().__init__('safety_controller')

        self.declare_parameter('max_linear_vel', 0.33)
        self.declare_parameter('max_angular_vel', 2.0)
        self.declare_parameter('max_linear_accel', 1.0)
        self.declare_parameter('max_angular_accel', 2.0)
        self.declare_parameter('manual_cmd_timeout_sec', 0.35)
        self.declare_parameter('nav_cmd_timeout_sec', 0.50)
        self.declare_parameter('odom_timeout_sec', 0.50)
        self.declare_parameter('joints_timeout_sec', 0.50)
        self.declare_parameter('scan_timeout_sec', 1.50)
        self.declare_parameter('imu_timeout_sec', 0.50)
        self.declare_parameter('localization_timeout_sec', 1.50)
        self.declare_parameter('require_autonomous_sensors', True)
        self.declare_parameter('manual_obstacle_stop_enabled', True)
        self.declare_parameter('manual_obstacle_stop_dist_m', 0.23)
        self.declare_parameter('lift_min', 0.0)
        self.declare_parameter('lift_max', 0.045)
        self.declare_parameter('lift_position_tolerance', 0.003)
        self.declare_parameter('lift_motion_timeout_sec', 5.0)
        self.declare_parameter('moving_linear_threshold', 0.04)
        self.declare_parameter('moving_angular_threshold', 0.08)
        self.declare_parameter('control_rate_hz', 20.0)

        self.max_lin = float(self.get_parameter('max_linear_vel').value)
        self.max_ang = float(self.get_parameter('max_angular_vel').value)
        self.max_lin_acc = float(self.get_parameter('max_linear_accel').value)
        self.max_ang_acc = float(self.get_parameter('max_angular_accel').value)
        self.manual_timeout = float(self.get_parameter('manual_cmd_timeout_sec').value)
        self.nav_timeout = float(self.get_parameter('nav_cmd_timeout_sec').value)
        self.odom_timeout = float(self.get_parameter('odom_timeout_sec').value)
        self.joints_timeout = float(self.get_parameter('joints_timeout_sec').value)
        self.scan_timeout = float(self.get_parameter('scan_timeout_sec').value)
        self.imu_timeout = float(self.get_parameter('imu_timeout_sec').value)
        self.loc_timeout = float(self.get_parameter('localization_timeout_sec').value)
        self.require_auto_sensors = bool(self.get_parameter('require_autonomous_sensors').value)
        self.manual_obstacle_stop = bool(self.get_parameter('manual_obstacle_stop_enabled').value)
        self.manual_stop_dist = float(self.get_parameter('manual_obstacle_stop_dist_m').value)
        self.lift_min = float(self.get_parameter('lift_min').value)
        self.lift_max = float(self.get_parameter('lift_max').value)
        self.lift_tol = float(self.get_parameter('lift_position_tolerance').value)
        self.lift_timeout = float(self.get_parameter('lift_motion_timeout_sec').value)
        self.mov_lin_th = float(self.get_parameter('moving_linear_threshold').value)
        self.mov_ang_th = float(self.get_parameter('moving_angular_threshold').value)
        rate_hz = max(5.0, float(self.get_parameter('control_rate_hz').value))
        self.dt = 1.0 / rate_hz

        # State
        self.mode = OperatingMode.IDLE
        self.estop_latched = False
        self.fault_latched = False
        self.latched_faults = []
        self.idle_requested = False
        self.faults = []
        self.active_source = 'none'

        # Sensor freshness (monotonic wall clock)
        self.odom_at = -math.inf
        self.joints_at = -math.inf
        self.scan_at = -math.inf
        self.imu_at = -math.inf
        self.loc_at = -math.inf
        self.odom_vx = 0.0
        self.odom_wz = 0.0
        self.fwd_min_scan = math.inf
        self.rear_min_scan = math.inf

        # Velocity inputs: source -> (vx, wz, timestamp)
        self.cmd_sources = {
            'teleop': (0.0, 0.0, -math.inf, 100, self.manual_timeout),
            'web': (0.0, 0.0, -math.inf, 90, self.manual_timeout),
            'joy': (0.0, 0.0, -math.inf, 80, self.manual_timeout),
            'docking': (0.0, 0.0, -math.inf, 60, self.nav_timeout),
            'nav': (0.0, 0.0, -math.inf, 50, self.nav_timeout),
        }
        self.out_vx = 0.0
        self.out_wz = 0.0
        self.last_tick_at = time.monotonic()

        # Lift state
        self.lift_pos = 0.0
        self.lift_target = None
        self.lift_cmd_at = -math.inf
        self.lift_status = 'IDLE'

        # Publishers (sole owners of cmd_vel and top_plate/position)
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.lift_pub = self.create_publisher(Float64, 'top_plate/position', 10)
        self.status_pub = self.create_publisher(String, 'control/status', 10)
        self.mode_pub = self.create_publisher(String, 'control/mode', 10)
        self.estop_pub = self.create_publisher(Bool, 'control/estop_active', 10)
        self.ready_pub = self.create_publisher(Bool, 'control/ready', 10)

        # Command inputs
        self.create_subscription(Twist, 'teleop/cmd_vel', lambda m: self._on_cmd('teleop', m), 10)
        self.create_subscription(Twist, 'web/cmd_vel', lambda m: self._on_cmd('web', m), 10)
        self.create_subscription(Twist, 'joy/cmd_vel', lambda m: self._on_cmd('joy', m), 10)
        self.create_subscription(Twist, 'docking/cmd_vel', lambda m: self._on_cmd('docking', m), 10)
        self.create_subscription(Twist, 'nav/cmd_vel', lambda m: self._on_cmd('nav', m), 10)
        self.create_subscription(Float64, 'lift/command', self._on_lift_cmd, 10)

        # Mode & E-stop topic interfaces (for rosbridge / CLI convenience)
        self.create_subscription(String, 'control/mode_request', self._on_mode_req, 10)
        self.create_subscription(Bool, 'control/estop', self._on_estop_topic, 10)

        # Services
        self.create_service(Trigger, 'control/estop_trigger', self._srv_estop)
        self.create_service(Trigger, 'control/estop_reset', self._srv_estop_reset)
        self.create_service(Trigger, 'control/fault_reset', self._srv_fault_reset)
        self.create_service(SetBool, 'control/manual_obstacle_stop', self._srv_manual_obstacle_stop)

        # Sensor telemetry
        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, 'odom', self._on_odom, sensor_qos)
        self.create_subscription(Odometry, 'odometry/filtered', self._on_localization, sensor_qos)
        self.create_subscription(JointState, 'joint_states', self._on_joints, sensor_qos)
        self.create_subscription(LaserScan, 'scan', self._on_scan, sensor_qos)
        self.create_subscription(Imu, 'imu/data', self._on_imu, sensor_qos)

        # Steady-clock safety timer remains active even if simulated /clock stalls
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(self.dt, self._tick, clock=self.steady_clock)
        self.status_tick_counter = 0
        self.get_logger().info('SafetyController started (centralized arbitration, E-stop, lift interlocks)')

    def _clear_all_commands(self):
        for src, (_vx, _wz, _ts, prio, tout) in self.cmd_sources.items():
            self.cmd_sources[src] = (0.0, 0.0, -math.inf, prio, tout)
        self.out_vx = 0.0
        self.out_wz = 0.0
        self.active_source = 'none'
        self.cmd_pub.publish(Twist())

    def _trigger_estop(self, reason: str):
        if not self.estop_latched:
            self.get_logger().warning(f'EMERGENCY STOP LATCHED: {reason}')
        self.estop_latched = True
        self.mode = OperatingMode.ESTOP
        self._clear_all_commands()

    def _latch_fault(self, reason: str):
        if reason not in self.latched_faults:
            self.latched_faults.append(reason)
        if not self.fault_latched:
            self.get_logger().error(f'FAULT LATCHED: {reason}')
        self.fault_latched = True
        if not self.estop_latched:
            self.mode = OperatingMode.FAULT
        self._clear_all_commands()

    def _reset_fault(self):
        if not self.fault_latched:
            return True, 'No fault active'
        if self.estop_latched:
            return False, 'Cannot reset fault while E-stop is latched'
        if self._is_robot_moving():
            return False, 'Cannot reset fault while robot is still moving'
        if not self._sensors_ready():
            return False, 'Cannot reset fault while base sensors (odom/joints) are unhealthy'
        self.fault_latched = False
        self.latched_faults = []
        if self.lift_status == 'TIMEOUT':
            self.lift_target = None
            self.lift_status = 'IDLE'
        self._clear_all_commands()
        self.mode = OperatingMode.IDLE if self.idle_requested else OperatingMode.MANUAL
        self.get_logger().info(f'Fault reset; mode={self.mode.value}')
        return True, f'Fault reset; mode={self.mode.value}'

    def _reset_estop(self):
        if not self.estop_latched:
            return True, 'E-stop is not active'
        if self._is_robot_moving():
            return False, 'Cannot reset E-stop while robot is still moving'
        self.estop_latched = False
        self._clear_all_commands()
        if self.fault_latched:
            self.mode = OperatingMode.FAULT
        elif self.idle_requested or not self._sensors_ready():
            self.mode = OperatingMode.IDLE
        else:
            self.mode = OperatingMode.MANUAL
        self.get_logger().info(f'E-stop reset; mode={self.mode.value}')
        return True, f'E-stop reset; mode={self.mode.value}'

    def _srv_estop(self, _req, res):
        self._trigger_estop('service_request')
        res.success = True
        res.message = 'Emergency stop latched'
        return res

    def _srv_estop_reset(self, _req, res):
        ok, msg = self._reset_estop()
        res.success = ok
        res.message = msg
        return res

    def _srv_fault_reset(self, _req, res):
        ok, msg = self._reset_fault()
        res.success = ok
        res.message = msg
        return res

    def _srv_manual_obstacle_stop(self, req, res):
        self.manual_obstacle_stop = bool(req.data)
        state = 'ENABLED' if self.manual_obstacle_stop else 'DISABLED'
        self.get_logger().info(f'Manual obstacle stop {state}')
        res.success = True
        res.message = f'Manual obstacle stop {state}'
        return res

    def _on_estop_topic(self, msg: Bool):
        if msg.data:
            self._trigger_estop('topic_request')
        else:
            self._reset_estop()

    def _on_mode_req(self, msg: String):
        req = msg.data.strip().upper()
        if req == OperatingMode.ESTOP.value:
            self._trigger_estop('mode_request')
            return
        if self.estop_latched or self.fault_latched:
            self.get_logger().warning(f'Ignored mode request {req} while ESTOP/FAULT is latched')
            return
        if req in (OperatingMode.IDLE.value, OperatingMode.MANUAL.value, OperatingMode.AUTONOMOUS.value):
            target = OperatingMode(req)
            if target == OperatingMode.AUTONOMOUS and not self._autonomous_ready():
                missing = self._missing_autonomous_sensors()
                self.get_logger().warning(f'Rejected AUTONOMOUS mode: unhealthy sensors ({", ".join(missing)})')
                return
            if target == OperatingMode.MANUAL and not self._sensors_ready():
                self.get_logger().warning('Rejected MANUAL mode: base sensors (odom/joints) not ready')
                return
            self.idle_requested = (target == OperatingMode.IDLE)
            if target != self.mode:
                self._clear_all_commands()
                self.mode = target
                self.get_logger().info(f'Operating mode switched to {self.mode.value}')

    def _on_odom(self, msg: Odometry):
        vx = msg.twist.twist.linear.x
        wz = msg.twist.twist.angular.z
        if math.isfinite(vx) and math.isfinite(wz):
            self.odom_at = time.monotonic()
            self.odom_vx = vx
            self.odom_wz = wz

    def _on_localization(self, msg: Odometry):
        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        if math.isfinite(px) and math.isfinite(py):
            self.loc_at = time.monotonic()

    def _on_joints(self, msg: JointState):
        if 'top_plate_joint' in msg.name:
            idx = msg.name.index('top_plate_joint')
            if idx < len(msg.position) and math.isfinite(msg.position[idx]):
                self.joints_at = time.monotonic()
                self.lift_pos = float(msg.position[idx])

    def _on_scan(self, msg: LaserScan):
        self.scan_at = time.monotonic()
        fwd = []
        rear = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            ang = msg.angle_min + i * msg.angle_increment
            ang = (ang + math.pi) % (2.0 * math.pi) - math.pi
            if abs(ang) <= math.radians(35.0):
                fwd.append(r)
            elif abs(ang) >= math.radians(145.0):
                rear.append(r)
        self.fwd_min_scan = min(fwd) if fwd else math.inf
        self.rear_min_scan = min(rear) if rear else math.inf

    def _on_imu(self, _msg: Imu):
        self.imu_at = time.monotonic()

    def _sensors_ready(self) -> bool:
        now = time.monotonic()
        return (now - self.odom_at) < self.odom_timeout and (now - self.joints_at) < self.joints_timeout

    def _missing_autonomous_sensors(self) -> list:
        now = time.monotonic()
        missing = []
        if (now - self.odom_at) >= self.odom_timeout:
            missing.append('odom')
        if (now - self.joints_at) >= self.joints_timeout:
            missing.append('joints')
        if self.require_auto_sensors:
            if (now - self.scan_at) >= self.scan_timeout:
                missing.append('scan')
            if (now - self.imu_at) >= self.imu_timeout:
                missing.append('imu')
            if (now - self.loc_at) >= self.loc_timeout:
                missing.append('localization')
        return missing

    def _autonomous_ready(self) -> bool:
        return len(self._missing_autonomous_sensors()) == 0

    def _is_robot_moving(self) -> bool:
        return abs(self.odom_vx) > self.mov_lin_th or abs(self.odom_wz) > self.mov_ang_th

    def _is_lift_moving(self) -> bool:
        if self.lift_target is None:
            return False
        return abs(self.lift_pos - self.lift_target) > self.lift_tol

    def _on_cmd(self, source: str, msg: Twist):
        vx = msg.linear.x
        wz = msg.angular.z
        if not (math.isfinite(vx) and math.isfinite(wz)):
            self.get_logger().warning(f'Rejected non-finite Twist from {source}')
            return
        if self.estop_latched or self.fault_latched or self.mode == OperatingMode.IDLE:
            return
        vx = max(-self.max_lin, min(self.max_lin, float(vx)))
        wz = max(-self.max_ang, min(self.max_ang, float(wz)))

        # Manual override of autonomous mode when non-zero manual command arrives
        if source in ('teleop', 'web', 'joy') and (abs(vx) > 1e-4 or abs(wz) > 1e-4):
            if self.mode == OperatingMode.AUTONOMOUS:
                self.get_logger().info(f'Manual override by {source}: switching AUTONOMOUS -> MANUAL')
                self.mode = OperatingMode.MANUAL
                for auto_src in ('nav', 'docking'):
                    _, _, _, p, t = self.cmd_sources[auto_src]
                    self.cmd_sources[auto_src] = (0.0, 0.0, -math.inf, p, t)

        if self.mode == OperatingMode.MANUAL and source not in ('teleop', 'web', 'joy'):
            return
        if self.mode == OperatingMode.AUTONOMOUS and source not in ('docking', 'nav'):
            return

        _old_vx, _old_wz, _old_ts, prio, tout = self.cmd_sources[source]
        self.cmd_sources[source] = (vx, wz, time.monotonic(), prio, tout)

    def _on_lift_cmd(self, msg: Float64):
        val = msg.data
        if not math.isfinite(val):
            self.get_logger().warning('Rejected non-finite lift command')
            return
        if self.estop_latched or self.fault_latched or self.mode in (OperatingMode.FAULT, OperatingMode.IDLE) or not self._sensors_ready():
            self.get_logger().warning('Rejected lift command: controller not ready, IDLE, FAULT, or E-stop active')
            return
        if self._is_robot_moving() or abs(self.out_vx) > 1e-4 or abs(self.out_wz) > 1e-4:
            self.get_logger().warning('Lift interlock: cannot move top plate while robot is driving')
            return
        clamped = max(self.lift_min, min(self.lift_max, float(val)))
        self.lift_target = clamped
        self.lift_cmd_at = time.monotonic()
        self.lift_status = 'MOVING'
        self.lift_pub.publish(Float64(data=clamped))

    def _slew_limit(self, current: float, target: float, max_rate: float, dt: float) -> float:
        delta = target - current
        max_step = max_rate * dt
        if abs(delta) <= max_step:
            return target
        return current + math.copysign(max_step, delta)

    def _tick(self):
        now = time.monotonic()
        dt = max(1e-3, min(0.2, now - self.last_tick_at))
        self.last_tick_at = now

        odom_ok = (now - self.odom_at) < self.odom_timeout
        joints_ok = (now - self.joints_at) < self.joints_timeout
        scan_ok = (now - self.scan_at) < self.scan_timeout
        imu_ok = (now - self.imu_at) < self.imu_timeout
        loc_ok = (now - self.loc_at) < self.loc_timeout

        self.faults = list(self.latched_faults)
        if not odom_ok and 'odom_stale' not in self.faults:
            self.faults.append('odom_stale')
        if not joints_ok and 'joints_stale' not in self.faults:
            self.faults.append('joints_stale')

        # Update lift status
        if self.lift_target is not None:
            if not self._is_lift_moving():
                self.lift_status = 'AT_TARGET'
            elif (now - self.lift_cmd_at) > self.lift_timeout:
                self.lift_status = 'TIMEOUT'
                self._latch_fault('lift_timeout')
            else:
                self.lift_status = 'MOVING'

        # Mode management
        if self.estop_latched:
            self.mode = OperatingMode.ESTOP
        elif self.fault_latched:
            self.mode = OperatingMode.FAULT
        elif self.mode == OperatingMode.AUTONOMOUS and not self._autonomous_ready():
            for missing in self._missing_autonomous_sensors():
                self._latch_fault(f'{missing}_stale')
        elif self.mode == OperatingMode.MANUAL and (not odom_ok or not joints_ok):
            if self._is_robot_moving() or abs(self.out_vx) > 1e-4 or abs(self.out_wz) > 1e-4:
                if not odom_ok:
                    self._latch_fault('odom_stale')
                if not joints_ok:
                    self._latch_fault('joints_stale')
            else:
                self._clear_all_commands()
                self.mode = OperatingMode.IDLE
        elif self.mode == OperatingMode.IDLE and not self.idle_requested and odom_ok and joints_ok:
            self._clear_all_commands()
            self.mode = OperatingMode.MANUAL

        # Arbitrate velocity command
        target_vx = 0.0
        target_wz = 0.0
        chosen_source = 'none'

        if self.mode in (OperatingMode.MANUAL, OperatingMode.AUTONOMOUS) and not self._is_lift_moving():
            allowed = ('teleop', 'web', 'joy') if self.mode == OperatingMode.MANUAL else ('docking', 'nav')
            best_prio = -1
            for src in allowed:
                vx, wz, ts, prio, tout = self.cmd_sources[src]
                if (now - ts) <= tout and prio > best_prio:
                    best_prio = prio
                    target_vx = vx
                    target_wz = wz
                    chosen_source = src
        elif self.mode in (OperatingMode.ESTOP, OperatingMode.FAULT, OperatingMode.IDLE):
            self.out_vx = 0.0
            self.out_wz = 0.0

        self.active_source = chosen_source
        if self.mode == OperatingMode.MANUAL and self.manual_obstacle_stop and scan_ok:
            if target_vx > 0.0 and self.fwd_min_scan < self.manual_stop_dist:
                target_vx = 0.0
                self.out_vx = min(0.0, self.out_vx)
                if 'manual_forward_obstacle' not in self.faults:
                    self.faults.append('manual_forward_obstacle')
            elif target_vx < 0.0 and self.rear_min_scan < self.manual_stop_dist:
                target_vx = 0.0
                self.out_vx = max(0.0, self.out_vx)
                if 'manual_rear_obstacle' not in self.faults:
                    self.faults.append('manual_rear_obstacle')

        if self.mode in (OperatingMode.MANUAL, OperatingMode.AUTONOMOUS):
            self.out_vx = self._slew_limit(self.out_vx, target_vx, self.max_lin_acc, dt)
            self.out_wz = self._slew_limit(self.out_wz, target_wz, self.max_ang_acc, dt)
            if abs(self.out_vx) < 1e-4:
                self.out_vx = 0.0
            if abs(self.out_wz) < 1e-4:
                self.out_wz = 0.0

        cmd = Twist()
        cmd.linear.x = self.out_vx
        cmd.angular.z = self.out_wz
        self.cmd_pub.publish(cmd)

        # Publish telemetry at 10 Hz
        self.status_tick_counter += 1
        if self.status_tick_counter % 2 == 0:
            ready = odom_ok and joints_ok and not self.estop_latched and not self.fault_latched and self.mode != OperatingMode.IDLE
            self.mode_pub.publish(String(data=self.mode.value))
            self.estop_pub.publish(Bool(data=self.estop_latched))
            self.ready_pub.publish(Bool(data=ready))
            payload = {
                'mode': self.mode.value,
                'active_source': self.active_source,
                'estop': self.estop_latched,
                'fault_latched': self.fault_latched,
                'manual_obstacle_stop': self.manual_obstacle_stop,
                'ready': ready,
                'faults': self.faults,
                'lift_position': round(self.lift_pos, 4),
                'lift_target': round(self.lift_target, 4) if self.lift_target is not None else None,
                'lift_status': self.lift_status,
                'sensor_health': {
                    'odom': odom_ok,
                    'joints': joints_ok,
                    'scan': scan_ok,
                    'imu': imu_ok,
                    'localization': loc_ok,
                },
            }
            self.status_pub.publish(String(data=json.dumps(payload)))


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = SafetyController()
    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        if rclpy.ok():
            node._clear_all_commands()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
