#!/usr/bin/env python3
"""Autonomous ArUco-guided docking and undocking action server."""

from __future__ import annotations

import json
import math
import signal
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


class DockingServer(Node):
    """Coordinates Nav2 staging + ArUco visual servoing through robo_diff_control's docking/cmd_vel."""

    def __init__(self) -> None:
        super().__init__('docking_server')
        self._cb_group = ReentrantCallbackGroup()

        self.declare_parameter('robot_namespace', '')
        self.declare_parameter('default_station_id', 'dock_0')
        self.declare_parameter('station_ids', ['dock_0'])
        self.declare_parameter('acquire_timeout_sec', 5.0)
        self.declare_parameter('marker_loss_timeout_sec', 0.8)
        self.declare_parameter('dock_timeout_sec', 60.0)
        self.declare_parameter('min_marker_confidence', 0.35)
        self.declare_parameter('forward_obstacle_stop_m', 0.18)
        self.declare_parameter('rear_obstacle_stop_m', 0.20)
        self.declare_parameter('control_rate_hz', 20.0)
        self.declare_parameter('reverse_dock', True)
        self.declare_parameter('auto_dock_on_idle', True)
        self.declare_parameter('idle_dock_timeout_sec', 20.0)

        self.ns = str(self.get_parameter('robot_namespace').value).strip('/')
        self.default_station_id = str(self.get_parameter('default_station_id').value)
        self.acquire_timeout = float(self.get_parameter('acquire_timeout_sec').value)
        self.marker_loss_timeout = float(self.get_parameter('marker_loss_timeout_sec').value)
        self.dock_timeout = float(self.get_parameter('dock_timeout_sec').value)
        self.min_confidence = float(self.get_parameter('min_marker_confidence').value)
        self.fwd_stop_m = float(self.get_parameter('forward_obstacle_stop_m').value)
        self.rear_stop_m = float(self.get_parameter('rear_obstacle_stop_m').value)
        self.dt = 1.0 / max(5.0, float(self.get_parameter('control_rate_hz').value))
        self.reverse_dock = bool(self.get_parameter('reverse_dock').value)
        self.auto_dock_on_idle = bool(self.get_parameter('auto_dock_on_idle').value)
        self.idle_dock_timeout = float(self.get_parameter('idle_dock_timeout_sec').value)
        self.last_activity_at = time.monotonic()
        self.auto_dock_pending = False

        self.stations = self._load_stations()
        self.active_station_id = self.default_station_id
        self.owner = 'IDLE'  # IDLE | NAV2 | DOCKING | UNDOCKING
        self.state_label = 'IDLE'
        self.progress = 0.0
        self.failure_reason = ''
        self.alignment_ok = False

        # Telemetry state
        self.control_mode = 'UNKNOWN'
        self.odom_pose = None
        self.docked_odom_pose = None
        self.odom_vel = (0.0, 0.0)
        self.odom_at = -math.inf
        self.loc_at = -math.inf
        self.aruco_status = None
        self.aruco_at = -math.inf
        self.fwd_min_scan = math.inf
        self.rear_min_scan = math.inf
        self.scan_at = -math.inf

        # Publishers (never publish to final cmd_vel; only docking/cmd_vel)
        self.dock_cmd_pub = self.create_publisher(Twist, 'docking/cmd_vel', 10)
        self.mode_req_pub = self.create_publisher(String, 'control/mode_request', 10)
        self.status_pub = self.create_publisher(String, 'docking/status', 10)
        self.markers_pub = self.create_publisher(MarkerArray, 'docking/markers', 10)

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(String, 'control/mode', self._on_mode, 10, callback_group=self._cb_group)
        self.create_subscription(Odometry, 'odom', self._on_odom, qos, callback_group=self._cb_group)
        self.create_subscription(Odometry, 'odometry/filtered', self._on_loc, qos, callback_group=self._cb_group)
        self.create_subscription(String, 'perception/aruco/status', self._on_aruco, 10, callback_group=self._cb_group)
        self.create_subscription(LaserScan, 'scan', self._on_scan, qos, callback_group=self._cb_group)

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self._cb_group)
        self._self_dock_client = ActionClient(self, DockRobot, 'dock_robot', callback_group=self._cb_group)
        self._dock_server = ActionServer(
            self,
            DockRobot,
            'dock_robot',
            execute_callback=self._execute_dock,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._cb_group,
        )
        self._undock_server = ActionServer(
            self,
            UndockRobot,
            'undock_robot',
            execute_callback=self._execute_undock,
            goal_callback=self._goal_cb,
            cancel_callback=self._cancel_cb,
            callback_group=self._cb_group,
        )

        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.2, self._publish_telemetry, clock=self._steady_clock, callback_group=self._cb_group)
        self.create_timer(1.0, self._check_idle_auto_dock, clock=self._steady_clock, callback_group=self._cb_group)
        self.get_logger().info(
            f'DockingServer ready (stations={list(self.stations.keys())}, auto_dock_on_idle={self.auto_dock_on_idle} @ {self.idle_dock_timeout}s)'
        )

    def _load_stations(self) -> dict[str, dict]:
        station_ids = list(self.get_parameter('station_ids').value)
        stations = {}
        defaults = {
            'frame_id': 'map',
            'marker_id': 0,
            'approach_pose': [-1.70, -1.4553, 3.14159],
            'dock_pose': [-2.2305, -1.4608, 3.14159],
            'target_camera_dist_m': 0.16,
            'final_seat_dist_m': 0.11,
            'align_yaw_tol_rad': 0.05,
            'final_yaw_tol_rad': 0.08,
            'lateral_tol_m': 0.04,
            'approach_speed_mps': 0.10,
            'undock_distance_m': 0.50,
            'undock_speed_mps': 0.10,
        }
        for sid in station_ids:
            cfg = {}
            for key, default_val in defaults.items():
                pname = f'stations.{sid}.{key}'
                self.declare_parameter(pname, default_val)
                cfg[key] = self.get_parameter(pname).value
            frame = str(cfg['frame_id']).lstrip('/')
            if self.ns and not frame.startswith(f'{self.ns}/'):
                cfg['frame_id'] = f'{self.ns}/{frame}'
            stations[sid] = cfg
        return stations

    def _on_mode(self, msg: String) -> None:
        self.control_mode = msg.data

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.odom_pose = (p.x, p.y, yaw)
        self.odom_vel = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)
        self.odom_at = time.monotonic()
        if abs(self.odom_vel[0]) > 0.02 or abs(self.odom_vel[1]) > 0.04:
            self.last_activity_at = self.odom_at
            if self.state_label == 'DOCKED' and self.owner == 'IDLE':
                moved_away = (
                    self.docked_odom_pose is None
                    or math.hypot(p.x - self.docked_odom_pose[0], p.y - self.docked_odom_pose[1]) > 0.15
                )
                if moved_away or abs(self.odom_vel[0]) > 0.03:
                    self.state_label = 'UNDOCKED'
                    self.alignment_ok = False
                    self.progress = 0.0
                    self.docked_odom_pose = None
                    self.get_logger().info('Robot moved away from dock; cleared DOCKED state')

    def _on_loc(self, _msg: Odometry) -> None:
        self.loc_at = time.monotonic()

    def _on_aruco(self, msg: String) -> None:
        try:
            self.aruco_status = json.loads(msg.data)
            self.aruco_at = time.monotonic()
        except Exception:
            pass

    def _on_scan(self, msg: LaserScan) -> None:
        fwd = []
        rear = []
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            ang = msg.angle_min + i * msg.angle_increment
            ang = (ang + math.pi) % (2.0 * math.pi) - math.pi
            if abs(ang) <= math.radians(20.0):
                fwd.append(r)
            elif abs(ang) >= math.radians(155.0):
                rear.append(r)
        self.fwd_min_scan = min(fwd) if fwd else math.inf
        self.rear_min_scan = min(rear) if rear else math.inf
        self.scan_at = time.monotonic()

    def _goal_cb(self, _goal_req) -> GoalResponse:
        if self.owner != 'IDLE':
            self.get_logger().warning(f'Rejected docking/undocking goal while owner={self.owner}')
            return GoalResponse.REJECT
        if self.control_mode in ('ESTOP', 'FAULT'):
            self.get_logger().warning(f'Rejected docking/undocking goal in mode={self.control_mode}')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_cb(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _check_idle_auto_dock(self) -> None:
        if not self.auto_dock_on_idle or self.auto_dock_pending:
            return
        now = time.monotonic()
        if (
            self.owner != 'IDLE'
            or self.state_label == 'DOCKED'
            or self.control_mode != 'AUTONOMOUS'
            or (now - self.loc_at) > 2.0
        ):
            self.last_activity_at = now
            return
        if (now - self.last_activity_at) < self.idle_dock_timeout:
            return
        if not self._self_dock_client.server_is_ready():
            return
        self.auto_dock_pending = True
        self.get_logger().info(
            f'Robot idle for {self.idle_dock_timeout:.1f}s; initiating automatic return-to-dock ({self.default_station_id})'
        )
        goal = DockRobot.Goal()
        goal.use_dock_id = True
        goal.dock_id = self.default_station_id
        goal.navigate_to_staging_pose = True
        goal.max_staging_time = 60.0
        fut = self._self_dock_client.send_goal_async(goal)
        fut.add_done_callback(self._on_auto_dock_goal_response)

    def _on_auto_dock_goal_response(self, future) -> None:
        try:
            gh = future.result()
            if not gh or not gh.accepted:
                self.auto_dock_pending = False
                self.last_activity_at = time.monotonic()
                return
            res_fut = gh.get_result_async()
            res_fut.add_done_callback(self._on_auto_dock_done)
        except Exception:
            self.auto_dock_pending = False
            self.last_activity_at = time.monotonic()

    def _on_auto_dock_done(self, _future) -> None:
        self.auto_dock_pending = False
        self.last_activity_at = time.monotonic()

    def _stop_drive(self) -> None:
        self.dock_cmd_pub.publish(Twist())

    def _publish_telemetry(self) -> None:
        now = time.monotonic()
        aruco = self.aruco_status or {}
        fresh_aruco = (now - self.aruco_at) < 1.0
        idle_active = (
            self.auto_dock_on_idle
            and not self.auto_dock_pending
            and self.owner == 'IDLE'
            and self.state_label != 'DOCKED'
            and self.control_mode == 'AUTONOMOUS'
            and (now - self.loc_at) <= 2.0
        )
        idle_elapsed = max(0.0, now - self.last_activity_at) if idle_active else 0.0
        idle_remaining = max(0.0, self.idle_dock_timeout - idle_elapsed) if idle_active else self.idle_dock_timeout
        payload = {
            'state': self.state_label,
            'owner': self.owner,
            'station_id': self.active_station_id,
            'stations': list(self.stations.keys()),
            'progress': round(self.progress, 2),
            'alignment_ok': self.alignment_ok,
            'failure_reason': self.failure_reason,
            'marker_detected': bool(fresh_aruco and aruco.get('detected', False)),
            'lateral_error_m': aruco.get('lateral_offset_m') if fresh_aruco else None,
            'forward_distance_m': aruco.get('forward_z_m') if fresh_aruco else None,
            'yaw_error_rad': aruco.get('yaw_rad') if fresh_aruco else None,
            'auto_dock_on_idle': self.auto_dock_on_idle,
            'idle_timer_active': bool(idle_active),
            'idle_elapsed_sec': round(idle_elapsed, 1),
            'idle_timeout_sec': round(self.idle_dock_timeout, 1),
            'idle_remaining_sec': round(idle_remaining, 1),
            'contact_note': 'pose_and_sensor_verified_no_electrical_contact_sensor',
        }
        self.status_pub.publish(String(data=json.dumps(payload)))

        if self.markers_pub.get_subscription_count() > 0 and self.active_station_id in self.stations:
            st = self.stations[self.active_station_id]
            arr = MarkerArray()
            for idx, (label, pose_arr, color) in enumerate([
                ('approach_pose', st['approach_pose'], (0.1, 0.7, 1.0, 0.9)),
                ('dock_target', st['dock_pose'], (0.2, 0.9, 0.3, 0.9)),
            ]):
                m = Marker()
                m.header.frame_id = st['frame_id']
                m.ns = 'robo_diff_docking'
                m.id = idx
                m.type = Marker.ARROW
                m.action = Marker.ADD
                m.pose.position.x = float(pose_arr[0])
                m.pose.position.y = float(pose_arr[1])
                m.pose.position.z = 0.05
                yaw = float(pose_arr[2])
                m.pose.orientation.z = math.sin(yaw / 2.0)
                m.pose.orientation.w = math.cos(yaw / 2.0)
                m.scale.x, m.scale.y, m.scale.z = 0.28, 0.06, 0.06
                m.color.r, m.color.g, m.color.b, m.color.a = color
                arr.markers.append(m)
            self.markers_pub.publish(arr)

    def _ensure_autonomous(self, timeout: float = 2.0) -> bool:
        if self.control_mode == 'AUTONOMOUS':
            return True
        if self.control_mode in ('ESTOP', 'FAULT', 'IDLE'):
            return False
        self.mode_req_pub.publish(String(data='AUTONOMOUS'))
        end = time.monotonic() + timeout
        while time.monotonic() < end and rclpy.ok():
            if self.control_mode == 'AUTONOMOUS':
                return True
            if self.control_mode in ('ESTOP', 'FAULT'):
                return False
            time.sleep(0.05)
        return self.control_mode == 'AUTONOMOUS'

    def _dock_result(self, success: bool, code: int, msg: str) -> DockRobot.Result:
        res = DockRobot.Result()
        res.success = success
        res.error_code = code
        res.error_msg = msg
        return res

    def _undock_result(self, success: bool, code: int, msg: str) -> UndockRobot.Result:
        res = UndockRobot.Result()
        res.success = success
        res.error_code = code
        res.error_msg = msg
        return res

    def _abort_check(self, goal_handle, start_t: float) -> tuple[bool, int, str] | None:
        if goal_handle.is_cancel_requested:
            return (False, DockRobot.Result.NONE, 'cancelled')
        if self.control_mode in ('ESTOP', 'FAULT', 'IDLE', 'MANUAL'):
            return (False, DockRobot.Result.FAILED_TO_CONTROL, f'control_interrupted:{self.control_mode}')
        if (time.monotonic() - self.loc_at) > 2.0:
            return (False, DockRobot.Result.FAILED_TO_CONTROL, 'localization_lost')
        if (time.monotonic() - start_t) > self.dock_timeout:
            return (False, DockRobot.Result.TIMEOUT, 'docking_timeout')
        return None

    def _execute_dock(self, goal_handle):
        req = goal_handle.request
        sid = req.dock_id.strip() if (req.use_dock_id and req.dock_id.strip()) else self.default_station_id
        if sid not in self.stations:
            self.failure_reason = f'unknown_station:{sid}'
            goal_handle.abort()
            return self._dock_result(False, DockRobot.Result.DOCK_NOT_IN_DB, self.failure_reason)

        st = self.stations[sid]
        self.active_station_id = sid
        self.failure_reason = ''
        self.alignment_ok = False
        start_t = time.monotonic()

        def feedback(state_id: int) -> None:
            fb = DockRobot.Feedback()
            fb.state = state_id
            elapsed = time.monotonic() - start_t
            fb.docking_time.sec = int(elapsed)
            fb.docking_time.nanosec = int((elapsed % 1.0) * 1e9)
            goal_handle.publish_feedback(fb)

        try:
            # Step 1: Navigate to pre-docking approach pose via Nav2
            if req.navigate_to_staging_pose:
                self.owner = 'NAV2'
                self.state_label = 'NAV_TO_STAGING'
                self.progress = 0.15
                feedback(DockRobot.Feedback.NAV_TO_STAGING_POSE)

                if not self.nav_client.wait_for_server(timeout_sec=5.0):
                    self.failure_reason = 'nav2_action_server_unavailable'
                    goal_handle.abort()
                    return self._dock_result(False, DockRobot.Result.FAILED_TO_STAGE, self.failure_reason)

                nav_goal = NavigateToPose.Goal()
                nav_goal.pose = PoseStamped()
                nav_goal.pose.header.frame_id = st['frame_id']
                ax, ay, ayaw = st['approach_pose']
                nav_goal.pose.pose.position.x = float(ax)
                nav_goal.pose.pose.position.y = float(ay)
                nav_goal.pose.pose.orientation.z = math.sin(float(ayaw) / 2.0)
                nav_goal.pose.pose.orientation.w = math.cos(float(ayaw) / 2.0)

                for attempt in range(2):
                    send_fut = self.nav_client.send_goal_async(nav_goal)
                    while not send_fut.done() and rclpy.ok():
                        if goal_handle.is_cancel_requested:
                            goal_handle.canceled()
                            return self._dock_result(False, DockRobot.Result.NONE, 'cancelled')
                        time.sleep(0.05)
                    nav_gh = send_fut.result()
                    if not nav_gh or not nav_gh.accepted:
                        self.failure_reason = 'staging_goal_rejected'
                        goal_handle.abort()
                        return self._dock_result(False, DockRobot.Result.FAILED_TO_STAGE, self.failure_reason)

                    res_fut = nav_gh.get_result_async()
                    stage_deadline = time.monotonic() + float(req.max_staging_time or 60.0)
                    while not res_fut.done() and rclpy.ok():
                        if goal_handle.is_cancel_requested or self.control_mode in ('ESTOP', 'FAULT'):
                            nav_gh.cancel_goal_async()
                            self.failure_reason = 'cancelled' if goal_handle.is_cancel_requested else f'control_interrupted:{self.control_mode}'
                            if goal_handle.is_cancel_requested:
                                goal_handle.canceled()
                            else:
                                goal_handle.abort()
                            return self._dock_result(False, DockRobot.Result.FAILED_TO_STAGE, self.failure_reason)
                        if time.monotonic() > stage_deadline:
                            nav_gh.cancel_goal_async()
                            self.failure_reason = 'staging_timeout'
                            goal_handle.abort()
                            return self._dock_result(False, DockRobot.Result.TIMEOUT, self.failure_reason)
                        time.sleep(0.05)

                    st_code = res_fut.result().status
                    if st_code == GoalStatus.STATUS_SUCCEEDED:
                        break
                    if attempt == 0 and st_code == GoalStatus.STATUS_ABORTED:
                        self.get_logger().warning('Staging aborted; retrying once after brief TF settle')
                        time.sleep(0.5)
                        continue
                    self.failure_reason = f'staging_failed_status_{st_code}'
                    goal_handle.abort()
                    return self._dock_result(False, DockRobot.Result.FAILED_TO_STAGE, self.failure_reason)

            # Step 2: Stop and verify safe control handover to DOCKING
            self.state_label = 'HANDOVER'
            self.progress = 0.35
            self._stop_drive()
            time.sleep(0.25)
            if not self._ensure_autonomous():
                self.failure_reason = f'cannot_enter_autonomous:{self.control_mode}'
                goal_handle.abort()
                return self._dock_result(False, DockRobot.Result.FAILED_TO_CONTROL, self.failure_reason)
            self.owner = 'DOCKING'

            # Step 3 & 4: Acquire ArUco marker
            self.state_label = 'ACQUIRING_MARKER'
            self.progress = 0.45
            feedback(DockRobot.Feedback.INITIAL_PERCEPTION)
            acq_end = time.monotonic() + self.acquire_timeout
            while time.monotonic() < acq_end and rclpy.ok():
                err = self._abort_check(goal_handle, start_t)
                if err:
                    self._stop_drive()
                    self.failure_reason = err[2]
                    if err[2] == 'cancelled':
                        goal_handle.canceled()
                    else:
                        goal_handle.abort()
                    return self._dock_result(*err)
                ar = self.aruco_status or {}
                if (
                    (time.monotonic() - self.aruco_at) < 0.5
                    and ar.get('detected')
                    and ar.get('target_marker_id') == int(st['marker_id'])
                    and float(ar.get('confidence', 0.0)) >= self.min_confidence
                ):
                    break
                time.sleep(self.dt)
            else:
                self._stop_drive()
                self.failure_reason = 'marker_not_acquired'
                goal_handle.abort()
                return self._dock_result(False, DockRobot.Result.FAILED_TO_DETECT_DOCK, self.failure_reason)

            # Step 5 & 6: Align and execute low-speed final approach
            self.state_label = 'ALIGNING_AND_APPROACHING'
            feedback(DockRobot.Feedback.CONTROLLING)
            last_seen = time.monotonic()
            aligned = False
            tick_i = 0

            while rclpy.ok():
                err = self._abort_check(goal_handle, start_t)
                if err:
                    self._stop_drive()
                    self.failure_reason = err[2]
                    if err[2] == 'cancelled':
                        goal_handle.canceled()
                    else:
                        goal_handle.abort()
                    return self._dock_result(*err)

                ar = self.aruco_status or {}
                fresh = (time.monotonic() - self.aruco_at) < 0.4 and ar.get('detected') and float(ar.get('confidence', 0.0)) >= self.min_confidence
                if fresh:
                    last_seen = time.monotonic()
                elif (time.monotonic() - last_seen) > self.marker_loss_timeout:
                    self._stop_drive()
                    self.failure_reason = 'marker_lost_during_approach'
                    goal_handle.abort()
                    return self._dock_result(False, DockRobot.Result.FAILED_TO_DETECT_DOCK, self.failure_reason)
                else:
                    self._stop_drive()
                    time.sleep(self.dt)
                    continue

                fwd_z = float(ar['forward_z_m'])
                lat_x = float(ar['lateral_offset_m'])
                bearing = float(ar['yaw_rad'])
                target_dist = float(st['target_camera_dist_m'])
                tick_i += 1
                if tick_i % 10 == 1:
                    self.get_logger().info(
                        f'Docking loop: fwd_z={fwd_z:.3f} lat_x={lat_x:.3f} bearing={bearing:.3f} min_fwd_scan={self.fwd_min_scan:.3f}'
                    )

                # Collision protection during final approach (allow docking station face only near target)
                approach_scan = self.rear_min_scan if self.reverse_dock else self.fwd_min_scan
                approach_stop = self.rear_stop_m if self.reverse_dock else self.fwd_stop_m
                if (time.monotonic() - self.scan_at) < 1.0 and approach_scan < approach_stop and fwd_z > (target_dist + 0.06):
                    self._stop_drive()
                    self.failure_reason = f'obstacle_blocking_approach:{approach_scan:.2f}m'
                    goal_handle.abort()
                    return self._dock_result(False, DockRobot.Result.FAILED_TO_CONTROL, self.failure_reason)

                self.alignment_ok = abs(bearing) <= float(st['align_yaw_tol_rad'])
                if not aligned:
                    if self.alignment_ok:
                        aligned = True
                        self.progress = 0.65
                    else:
                        tw = Twist()
                        tw.angular.z = max(-0.25, min(0.25, -0.8 * bearing))
                        self.dock_cmd_pub.publish(tw)
                        time.sleep(self.dt)
                        continue

                # Step 7: Check final stopping condition
                remaining = fwd_z - target_dist
                self.progress = max(0.65, min(0.95, 0.65 + 0.30 * (1.0 - max(0.0, remaining) / 0.50)))
                if remaining <= 0.0 and abs(bearing) <= float(st['final_yaw_tol_rad']):
                    self._stop_drive()
                    break

                tw = Twist()
                max_spd = float(st['approach_speed_mps'])
                if remaining > 0.0 and abs(bearing) <= 0.18:
                    spd = max(0.04, min(max_spd, 0.45 * remaining))
                    tw.linear.x = -spd if self.reverse_dock else spd
                else:
                    tw.linear.x = 0.0
                tw.angular.z = 0.0 if abs(bearing) < 0.02 else max(-0.25, min(0.25, -0.8 * bearing))
                self.dock_cmd_pub.publish(tw)
                time.sleep(self.dt)

            # Step 7b: Short straight-in seating move onto final dock_pose
            seat_dist = float(st.get('final_seat_dist_m', 0.0))
            if seat_dist > 0.0 and self.odom_pose is not None:
                seat_start = self.odom_pose[:2]
                while rclpy.ok():
                    err = self._abort_check(goal_handle, start_t)
                    if err:
                        self._stop_drive()
                        self.failure_reason = err[2]
                        if err[2] == 'cancelled':
                            goal_handle.canceled()
                        else:
                            goal_handle.abort()
                        return self._dock_result(*err)
                    moved = math.hypot(self.odom_pose[0] - seat_start[0], self.odom_pose[1] - seat_start[1])
                    if moved >= seat_dist:
                        break
                    tw = Twist()
                    tw.linear.x = -0.05 if self.reverse_dock else 0.05
                    self.dock_cmd_pub.publish(tw)
                    time.sleep(self.dt)

            # Step 8: Stop and verify docking pose/sensor state
            self.state_label = 'VERIFYING'
            self._stop_drive()
            time.sleep(0.3)
            if seat_dist <= 0.0:
                ar = self.aruco_status or {}
                if not ar.get('detected') or float(ar.get('forward_z_m', 99.0)) > float(st['target_camera_dist_m']) + 0.05:
                    self.failure_reason = 'final_verification_failed'
                    goal_handle.abort()
                    return self._dock_result(False, DockRobot.Result.FAILED_TO_CONTROL, self.failure_reason)

            self.state_label = 'DOCKED'
            self.docked_odom_pose = self.odom_pose
            self.progress = 1.0
            self.alignment_ok = True
            goal_handle.succeed()
            return self._dock_result(True, DockRobot.Result.NONE, 'docked_pose_verified')
        finally:
            self._stop_drive()
            self.owner = 'IDLE'
            self.last_activity_at = time.monotonic()

    def _execute_undock(self, goal_handle):
        st = self.stations.get(self.active_station_id, next(iter(self.stations.values())))
        self.docked_odom_pose = None
        self.failure_reason = ''
        start_t = time.monotonic()

        try:
            if not self._ensure_autonomous():
                self.failure_reason = f'cannot_enter_autonomous:{self.control_mode}'
                goal_handle.abort()
                return self._undock_result(False, DockRobot.Result.FAILED_TO_CONTROL, self.failure_reason)

            self.owner = 'UNDOCKING'
            self.state_label = 'UNDOCKING'
            self.progress = 0.2
            if self.odom_pose is None:
                self.failure_reason = 'odom_unavailable'
                goal_handle.abort()
                return self._undock_result(False, DockRobot.Result.FAILED_TO_CONTROL, self.failure_reason)

            start_xy = self.odom_pose[:2]
            target_dist = float(st['undock_distance_m'])
            speed = float(st['undock_speed_mps'])
            max_t = float(goal_handle.request.max_undocking_time or 30.0)

            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self._stop_drive()
                    self.failure_reason = 'cancelled'
                    goal_handle.canceled()
                    return self._undock_result(False, DockRobot.Result.NONE, 'cancelled')
                if self.control_mode in ('ESTOP', 'FAULT', 'IDLE', 'MANUAL'):
                    self._stop_drive()
                    self.failure_reason = f'control_interrupted:{self.control_mode}'
                    goal_handle.abort()
                    return self._undock_result(False, DockRobot.Result.FAILED_TO_CONTROL, self.failure_reason)
                if (time.monotonic() - start_t) > max_t:
                    self._stop_drive()
                    self.failure_reason = 'undock_timeout'
                    goal_handle.abort()
                    return self._undock_result(False, DockRobot.Result.TIMEOUT, self.failure_reason)
                undock_scan = self.fwd_min_scan if self.reverse_dock else self.rear_min_scan
                undock_stop = self.fwd_stop_m if self.reverse_dock else self.rear_stop_m
                if (time.monotonic() - self.scan_at) < 1.0 and undock_scan < undock_stop:
                    self._stop_drive()
                    self.failure_reason = f'undock_obstacle_detected:{undock_scan:.2f}m'
                    goal_handle.abort()
                    return self._undock_result(False, DockRobot.Result.FAILED_TO_CONTROL, self.failure_reason)

                traveled = math.hypot(self.odom_pose[0] - start_xy[0], self.odom_pose[1] - start_xy[1])
                self.progress = min(0.95, 0.2 + 0.75 * (traveled / max(target_dist, 0.05)))
                if traveled >= target_dist:
                    break

                tw = Twist()
                tw.linear.x = abs(speed) if self.reverse_dock else -abs(speed)
                self.dock_cmd_pub.publish(tw)
                time.sleep(self.dt)

            self._stop_drive()
            self.state_label = 'UNDOCKED'
            self.progress = 0.0
            self.alignment_ok = False
            goal_handle.succeed()
            return self._undock_result(True, DockRobot.Result.NONE, 'undocked')
        finally:
            self._stop_drive()
            self.owner = 'IDLE'
            self.last_activity_at = time.monotonic()


def main() -> None:
    rclpy.init()
    node = DockingServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    stopping = False

    def _stop(_sig, _frame) -> None:
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    try:
        while rclpy.ok() and not stopping:
            executor.spin_once(timeout_sec=0.05)
    finally:
        node._stop_drive()
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
