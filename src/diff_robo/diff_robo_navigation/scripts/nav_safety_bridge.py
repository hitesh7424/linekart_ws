#!/usr/bin/env python3
"""Coordinate Nav2 goal lifecycle with diff_robo_control operating modes."""

import signal
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String


class NavSafetyBridge(Node):
    def __init__(self):
        super().__init__('nav_safety_bridge')
        self.declare_parameter('max_cancel_retries', 5)
        self.declare_parameter('cancel_retry_interval_sec', 0.4)
        self.max_cancel_retries = int(self.get_parameter('max_cancel_retries').value)
        self.retry_interval = float(self.get_parameter('cancel_retry_interval_sec').value)

        self.mode = 'UNKNOWN'
        self.nav_active = False
        self.cancel_pending = False
        self.cancel_in_flight = False
        self.cancel_retries = 0
        self.last_cancel_at = 0.0
        self.action_server_lost_logged = False

        self.mode_req_pub = self.create_publisher(String, 'control/mode_request', 10)
        self.cancel_client = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')

        self.create_subscription(String, 'control/mode', self._on_mode, 10)
        self.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status', self._on_nav_status, 10)

        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self._on_timer, clock=self.steady_clock)
        self.get_logger().info('NavSafetyBridge started (coordinating Nav2 with diff_robo_control)')

    def _on_mode(self, msg: String):
        prev = self.mode
        self.mode = msg.data
        if prev == 'AUTONOMOUS' and self.mode in ('MANUAL', 'ESTOP', 'FAULT', 'IDLE') and self.nav_active:
            self.get_logger().info(f'Mode changed to {self.mode}: cancelling active Nav2 goal')
            self._request_cancel()

    def _on_nav_status(self, msg: GoalStatusArray):
        active = any(
            s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
            for s in msg.status_list
        )
        if active and not self.nav_active:
            if self.mode not in ('ESTOP', 'FAULT', 'IDLE'):
                self.mode_req_pub.publish(String(data='AUTONOMOUS'))
            else:
                self._request_cancel()
        if not active and self.cancel_pending:
            self.cancel_pending = False
            self.cancel_retries = 0
        self.nav_active = active

    def _request_cancel(self):
        self.cancel_pending = True
        self.cancel_retries = 0
        self.action_server_lost_logged = False
        self._attempt_cancel()

    def _on_timer(self):
        if not self.cancel_pending or self.cancel_in_flight:
            return
        if not self.nav_active:
            self.cancel_pending = False
            return
        if (time.monotonic() - self.last_cancel_at) >= self.retry_interval:
            self._attempt_cancel()

    def _attempt_cancel(self):
        if self.cancel_in_flight:
            return
        if not self.cancel_client.service_is_ready():
            self.last_cancel_at = time.monotonic()
            self.cancel_retries += 1
            if not self.action_server_lost_logged:
                self.get_logger().warning('Nav2 cancel_goal service unavailable (action server lost/not ready); retrying')
                self.action_server_lost_logged = True
            if self.cancel_retries >= self.max_cancel_retries:
                self.get_logger().error('Nav2 action server lost: exceeded cancel_goal retries')
                self.cancel_pending = False
            return

        self.action_server_lost_logged = False
        self.cancel_in_flight = True
        self.last_cancel_at = time.monotonic()
        fut = self.cancel_client.call_async(CancelGoal.Request())
        fut.add_done_callback(self._on_cancel_done)

    def _on_cancel_done(self, future):
        self.cancel_in_flight = False
        try:
            res = future.result()
        except Exception as exc:
            self.cancel_retries += 1
            self.get_logger().warning(f'Nav2 cancel_goal call failed ({exc}); retry {self.cancel_retries}/{self.max_cancel_retries}')
            if self.cancel_retries >= self.max_cancel_retries:
                self.cancel_pending = False
            return

        if res.return_code == CancelGoal.Response.ERROR_NONE:
            self.get_logger().info(f'Nav2 cancel_goal accepted ({len(res.goals_canceling)} goal(s) canceling)')
            self.cancel_pending = False
            self.cancel_retries = 0
        else:
            self.cancel_retries += 1
            self.get_logger().warning(
                f'Nav2 cancel_goal returned error code {res.return_code}; retry {self.cancel_retries}/{self.max_cancel_retries}'
            )
            if self.cancel_retries >= self.max_cancel_retries:
                self.get_logger().error('Exceeded Nav2 cancel_goal retries')
                self.cancel_pending = False


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = NavSafetyBridge()
    stopping = False

    def request_stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, request_stop)
    signal.signal(signal.SIGTERM, request_stop)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
