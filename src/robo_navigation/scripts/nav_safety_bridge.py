#!/usr/bin/env python3
"""Coordinate Nav2 goal lifecycle with robo_control operating modes."""

import signal

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import String


class NavSafetyBridge(Node):
    def __init__(self):
        super().__init__('nav_safety_bridge')
        self.mode = 'UNKNOWN'
        self.nav_active = False

        self.mode_req_pub = self.create_publisher(String, 'control/mode_request', 10)
        self.cancel_client = self.create_client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')

        self.create_subscription(String, 'control/mode', self._on_mode, 10)
        self.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status', self._on_nav_status, 10)
        self.get_logger().info('NavSafetyBridge started (coordinating Nav2 with robo_control)')

    def _on_mode(self, msg: String):
        prev = self.mode
        self.mode = msg.data
        if prev == 'AUTONOMOUS' and self.mode in ('MANUAL', 'ESTOP', 'FAULT', 'IDLE') and self.nav_active:
            self.get_logger().info(f'Mode changed to {self.mode}: cancelling active Nav2 goal')
            self._cancel_all_goals()

    def _on_nav_status(self, msg: GoalStatusArray):
        active = any(
            s.status in (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
            for s in msg.status_list
        )
        if active and not self.nav_active:
            if self.mode not in ('ESTOP', 'FAULT'):
                self.mode_req_pub.publish(String(data='AUTONOMOUS'))
            else:
                self._cancel_all_goals()
        self.nav_active = active

    def _cancel_all_goals(self):
        if self.cancel_client.service_is_ready():
            self.cancel_client.call_async(CancelGoal.Request())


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
