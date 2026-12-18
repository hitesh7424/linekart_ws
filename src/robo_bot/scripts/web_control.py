#!/usr/bin/env python3
"""Local browser control relay for a simulated robo_bot."""

import math
import signal
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, Float64


class WebControl(Node):
    def __init__(self):
        super().__init__('web_control')
        self.drive_pub = self.create_publisher(Twist, 'cmd_vel', 1)
        self.lift_pub = self.create_publisher(Float64, 'top_plate/position', 1)
        self.ready_pub = self.create_publisher(Bool, 'web/ready', 1)
        telemetry_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, 'odom', self.on_odom, telemetry_qos)
        self.create_subscription(JointState, 'joint_states', self.on_joints, telemetry_qos)
        self.create_subscription(Twist, 'web/drive', self.on_drive, 1)
        self.create_subscription(Float64, 'web/lift', self.on_lift, 1)
        self.odom_at = self.joints_at = self.command_at = -math.inf
        self.moving = True
        self.driving = False
        self.create_timer(0.1, self.tick)

    def ready(self):
        return time.monotonic() - self.odom_at < 0.5

    def on_odom(self, msg):
        v, w = msg.twist.twist.linear.x, msg.twist.twist.angular.z
        if math.isfinite(v) and math.isfinite(w):
            self.odom_at = time.monotonic()
            self.moving = abs(v) > 0.04 or abs(w) > 0.08

    def on_joints(self, msg):
        if 'top_plate_joint' in msg.name:
            index = msg.name.index('top_plate_joint')
            if index < len(msg.position) and math.isfinite(msg.position[index]):
                self.joints_at = time.monotonic()

    def stop(self):
        self.drive_pub.publish(Twist())
        self.driving = False

    def on_drive(self, msg):
        v, w = msg.linear.x, msg.angular.z
        if not math.isfinite(v) or not math.isfinite(w) or not self.ready():
            if self.driving:
                self.stop()
            return
        command = Twist()
        command.linear.x = max(-0.33, min(0.33, v))
        command.angular.z = max(-2.0, min(2.0, w))
        self.drive_pub.publish(command)
        self.driving = bool(command.linear.x or command.angular.z)
        self.command_at = time.monotonic()

    def on_lift(self, msg):
        if (self.ready() and not self.driving and not self.moving
                and time.monotonic() - self.joints_at < 0.5
                and math.isfinite(msg.data) and 0.0 <= msg.data <= 0.045):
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
