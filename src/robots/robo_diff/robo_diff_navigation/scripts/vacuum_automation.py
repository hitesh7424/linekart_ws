#!/usr/bin/env python3
"""Vacuum robot coverage automation service using Nav2 and autonomous docking."""

from __future__ import annotations

import json
import math
import signal
import threading
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import DockRobot, NavigateToPose, UndockRobot
import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


class VacuumAutomation(Node):
    """Orchestrates room-by-room vacuum sweeps and automatic return-to-dock."""

    def __init__(self) -> None:
        super().__init__('vacuum_automation')
        self._cb_group = ReentrantCallbackGroup()

        self.declare_parameter('return_to_dock', True)
        self.declare_parameter('default_station_id', 'dock_0')
        self.declare_parameter('room_order', ['hall', 'bedroom1', 'bedroom2', 'kitchen'])

        self.return_to_dock = bool(self.get_parameter('return_to_dock').value)
        self.station_id = str(self.get_parameter('default_station_id').value)
        self.room_order = list(self.get_parameter('room_order').value)
        self.zones = self._load_zones()

        self.state = 'IDLE'  # IDLE | UNDOCKING | CLEANING | RETURNING_TO_DOCK | DONE | STOPPED | FAILED
        self.active_room = ''
        self.wp_index = 0
        self.total_wps = 0
        self.last_error = ''
        self.control_mode = 'UNKNOWN'
        self.dock_state = 'IDLE'

        self._lock = threading.Lock()
        self._cancel_event = threading.Event()
        self._worker: threading.Thread | None = None
        self._active_nav_gh = None
        self._active_dock_gh = None

        self.status_pub = self.create_publisher(String, 'vacuum/status', 10)
        self.create_subscription(String, 'control/mode', self._on_mode, 10, callback_group=self._cb_group)
        self.create_subscription(String, 'docking/status', self._on_dock_status, 10, callback_group=self._cb_group)
        self.create_subscription(String, 'vacuum/command', self._on_command, 10, callback_group=self._cb_group)

        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self._cb_group)
        self.dock_client = ActionClient(self, DockRobot, 'dock_robot', callback_group=self._cb_group)
        self.undock_client = ActionClient(self, UndockRobot, 'undock_robot', callback_group=self._cb_group)

        self.create_service(Trigger, 'vacuum/start', self._srv_start_all, callback_group=self._cb_group)
        self.create_service(Trigger, 'vacuum/stop', self._srv_stop, callback_group=self._cb_group)
        for room in self.room_order:
            self.create_service(
                Trigger,
                f'vacuum/clean_{room}',
                lambda _req, res, r=room: self._srv_start_room(r, res),
                callback_group=self._cb_group,
            )

        self.create_timer(0.5, self._publish_status, callback_group=self._cb_group)
        self.get_logger().info(f'VacuumAutomation ready (zones={list(self.zones.keys())})')

    def _load_zones(self) -> dict[str, list[list[float]]]:
        defaults = {
            'hall': [[-1.5, 0.4, 0.0], [-0.8, 0.4, 1.57], [-0.8, 0.9, 3.14], [-1.5, 0.9, -1.57]],
            'bedroom1': [[-1.6, -1.6, -1.57], [-2.0, -2.0, 3.14], [-2.2, -2.4, 0.0], [-1.6, -2.2, 1.57]],
            'bedroom2': [[1.6, 1.8, 0.0], [2.2, 1.8, 1.57], [2.2, 2.2, 3.14], [1.6, 2.2, -1.57]],
            'kitchen': [[2.0, -1.2, 0.0], [2.4, -1.2, -1.57], [2.4, -1.6, 3.14], [2.0, -1.6, 1.57]],
        }
        zones: dict[str, list[list[float]]] = {}
        for room in self.room_order:
            flat_default = [v for wp in defaults.get(room, []) for v in wp]
            self.declare_parameter(f'zones.{room}', flat_default)
            raw = self.get_parameter(f'zones.{room}').value
            if raw and isinstance(raw[0], (list, tuple)):
                zones[room] = [[float(x) for x in wp[:3]] for wp in raw]
            else:
                pts = [float(x) for x in raw]
                zones[room] = [pts[i:i + 3] for i in range(0, len(pts) - 2, 3)]
        return zones

    def _on_mode(self, msg: String) -> None:
        self.control_mode = msg.data
        if self.state in ('UNDOCKING', 'CLEANING', 'RETURNING_TO_DOCK') and msg.data in ('ESTOP', 'FAULT', 'MANUAL'):
            self.last_error = f'interrupted_by_mode:{msg.data}'
            self._cancel_event.set()
            self._cancel_active_goals()

    def _on_dock_status(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self.dock_state = str(data.get('state', 'IDLE'))
        except Exception:
            pass

    def _on_command(self, msg: String) -> None:
        cmd = msg.data.strip().lower()
        if cmd in ('start', 'all'):
            self._start_rooms(self.room_order)
        elif cmd == 'stop':
            self._request_stop()
        elif cmd in self.zones:
            self._start_rooms([cmd])

    def _srv_start_all(self, _req, res: Trigger.Response) -> Trigger.Response:
        ok, msg = self._start_rooms(self.room_order)
        res.success = ok
        res.message = msg
        return res

    def _srv_start_room(self, room: str, res: Trigger.Response) -> Trigger.Response:
        ok, msg = self._start_rooms([room])
        res.success = ok
        res.message = msg
        return res

    def _srv_stop(self, _req, res: Trigger.Response) -> Trigger.Response:
        self._request_stop()
        res.success = True
        res.message = 'Vacuum automation stop requested'
        return res

    def _start_rooms(self, rooms: list[str]) -> tuple[bool, str]:
        with self._lock:
            if self._worker is not None and self._worker.is_alive():
                return False, f'Vacuum already running (state={self.state}, room={self.active_room})'
            if self.control_mode in ('ESTOP', 'FAULT'):
                return False, f'Cannot start vacuum in mode={self.control_mode}'
            plan = [(r, wp) for r in rooms for wp in self.zones.get(r, [])]
            if not plan:
                return False, 'No vacuum waypoints configured'
            self._cancel_event.clear()
            self.last_error = ''
            self.wp_index = 0
            self.total_wps = len(plan)
            self.active_room = rooms[0]
            self.state = 'CLEANING'
            self._worker = threading.Thread(target=self._run_plan, args=(plan,), daemon=True)
            self._worker.start()
            return True, f'Started vacuum cleaning ({len(rooms)} zone(s), {len(plan)} waypoints)'

    def _request_stop(self) -> None:
        self._cancel_event.set()
        self._cancel_active_goals()
        if self.state in ('UNDOCKING', 'CLEANING', 'RETURNING_TO_DOCK'):
            self.state = 'STOPPED'

    def _cancel_active_goals(self) -> None:
        if self._active_nav_gh is not None:
            try:
                self._active_nav_gh.cancel_goal_async()
            except Exception:
                pass
        if self._active_dock_gh is not None:
            try:
                self._active_dock_gh.cancel_goal_async()
            except Exception:
                pass

    def _run_plan(self, plan: list[tuple[str, list[float]]]) -> None:
        try:
            if self.dock_state == 'DOCKED':
                self.state = 'UNDOCKING'
                if not self._call_undock():
                    if not self._cancel_event.is_set():
                        self.state = 'FAILED'
                    return

            self.state = 'CLEANING'
            for idx, (room, wp) in enumerate(plan, start=1):
                if self._cancel_event.is_set():
                    self.state = 'STOPPED'
                    return
                self.active_room = room
                self.wp_index = idx
                if not self._navigate_to(wp[0], wp[1], wp[2]):
                    if not self._cancel_event.is_set():
                        self.state = 'FAILED'
                    return

            if self.return_to_dock and not self._cancel_event.is_set():
                self.state = 'RETURNING_TO_DOCK'
                self.active_room = self.station_id
                if not self._call_dock():
                    if not self._cancel_event.is_set():
                        self.state = 'FAILED'
                    return

            if not self._cancel_event.is_set():
                self.state = 'DONE'
                self.active_room = ''
                self.get_logger().info('Vacuum cleaning cycle complete')
        except Exception as exc:
            self.last_error = str(exc)
            self.state = 'FAILED'
            self.get_logger().error(f'Vacuum automation error: {exc}')

    def _navigate_to(self, x: float, y: float, yaw: float) -> bool:
        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.last_error = 'navigate_to_pose_unavailable'
            return False
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = math.sin(float(yaw) / 2.0)
        goal.pose.pose.orientation.w = math.cos(float(yaw) / 2.0)

        send_fut = self.nav_client.send_goal_async(goal)
        while not send_fut.done() and rclpy.ok():
            if self._cancel_event.is_set():
                return False
            time.sleep(0.05)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            self.last_error = 'nav_goal_rejected'
            return False
        self._active_nav_gh = gh
        res_fut = gh.get_result_async()
        while not res_fut.done() and rclpy.ok():
            if self._cancel_event.is_set():
                gh.cancel_goal_async()
                return False
            time.sleep(0.1)
        self._active_nav_gh = None
        res = res_fut.result()
        if res.status != GoalStatus.STATUS_SUCCEEDED:
            self.last_error = f'nav_failed_status_{res.status}'
            return False
        return True

    def _call_undock(self) -> bool:
        if not self.undock_client.wait_for_server(timeout_sec=5.0):
            self.last_error = 'undock_server_unavailable'
            return False
        goal = UndockRobot.Goal()
        goal.max_undocking_time = 30.0
        send_fut = self.undock_client.send_goal_async(goal)
        while not send_fut.done() and rclpy.ok():
            if self._cancel_event.is_set():
                return False
            time.sleep(0.05)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            self.last_error = 'undock_rejected'
            return False
        self._active_dock_gh = gh
        res_fut = gh.get_result_async()
        while not res_fut.done() and rclpy.ok():
            if self._cancel_event.is_set():
                gh.cancel_goal_async()
                return False
            time.sleep(0.1)
        self._active_dock_gh = None
        return bool(res_fut.result().result.success)

    def _call_dock(self) -> bool:
        if not self.dock_client.wait_for_server(timeout_sec=5.0):
            self.last_error = 'dock_server_unavailable'
            return False
        goal = DockRobot.Goal()
        goal.use_dock_id = True
        goal.dock_id = self.station_id
        goal.navigate_to_staging_pose = True
        goal.max_staging_time = 60.0
        send_fut = self.dock_client.send_goal_async(goal)
        while not send_fut.done() and rclpy.ok():
            if self._cancel_event.is_set():
                return False
            time.sleep(0.05)
        gh = send_fut.result()
        if not gh or not gh.accepted:
            self.last_error = 'dock_rejected'
            return False
        self._active_dock_gh = gh
        res_fut = gh.get_result_async()
        while not res_fut.done() and rclpy.ok():
            if self._cancel_event.is_set():
                gh.cancel_goal_async()
                return False
            time.sleep(0.1)
        self._active_dock_gh = None
        return bool(res_fut.result().result.success)

    def _publish_status(self) -> None:
        prog = round(self.wp_index / self.total_wps, 2) if self.total_wps > 0 else 0.0
        payload = {
            'state': self.state,
            'active_room': self.active_room,
            'waypoint_index': self.wp_index,
            'total_waypoints': self.total_wps,
            'progress': prog,
            'last_error': self.last_error,
        }
        self.status_pub.publish(String(data=json.dumps(payload)))


def main() -> None:
    rclpy.init()
    node = VacuumAutomation()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    def _sig(_signum, _frame):
        node._request_stop()
        rclpy.try_shutdown()

    signal.signal(signal.SIGINT, _sig)
    signal.signal(signal.SIGTERM, _sig)
    try:
        executor.spin()
    finally:
        node._request_stop()
        executor.shutdown()
        node.destroy_node()


if __name__ == '__main__':
    main()
