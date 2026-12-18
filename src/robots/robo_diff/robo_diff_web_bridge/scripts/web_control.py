#!/usr/bin/env python3
"""Local browser control relay routing through robo_diff_control centralized safety."""

import math
import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool, Float64


class WebControl(Node):
    def __init__(self):
        super().__init__('web_control')
        self.drive_pub = self.create_publisher(Twist, 'web/cmd_vel', 1)
        self.lift_pub = self.create_publisher(Float64, 'lift/command', 1)
        self.ready_pub = self.create_publisher(Bool, 'web/ready', 1)

        telemetry_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Bool, 'control/ready', self.on_control_ready, telemetry_qos)
        self.create_subscription(Twist, 'web/drive', self.on_drive, 1)
        self.create_subscription(Float64, 'web/lift', self.on_lift, 1)

        self.control_ready = False
        self.control_at = -math.inf
        self.command_at = -math.inf
        self.driving = False
        self.create_timer(0.1, self.tick)

    def ready(self):
        return self.control_ready and (time.monotonic() - self.control_at < 0.8)

    def on_control_ready(self, msg: Bool):
        self.control_ready = bool(msg.data)
        self.control_at = time.monotonic()

    def stop(self):
        self.drive_pub.publish(Twist())
        self.driving = False

    def on_drive(self, msg: Twist):
        v, w = msg.linear.x, msg.angular.z
        if not math.isfinite(v) or not math.isfinite(w) or not self.ready():
            if self.driving:
                self.stop()
            return
        command = Twist()
        command.linear.x = float(v)
        command.angular.z = float(w)
        self.drive_pub.publish(command)
        self.driving = bool(command.linear.x or command.angular.z)
        self.command_at = time.monotonic()

    def on_lift(self, msg: Float64):
        if self.ready() and not self.driving and math.isfinite(msg.data):
            self.lift_pub.publish(msg)

    def tick(self):
        ready = self.ready()
        self.ready_pub.publish(Bool(data=ready))
        if self.driving and (not ready or time.monotonic() - self.command_at > 0.35):
            self.stop()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = WebControl()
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
            if node.driving:
                node.stop()
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    main()
