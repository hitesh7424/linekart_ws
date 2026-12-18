#!/usr/bin/env python3
"""Configurable IR camera line-detection node (perception only, no active motion control)."""

from __future__ import annotations

import json
import math
import signal

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String


class LineDetector(Node):
    """Detects a floor line in `/ir_sensor/image_raw` and publishes lateral/heading errors."""

    def __init__(self) -> None:
        super().__init__('line_detector')
        self.declare_parameter('image_topic', 'ir_sensor/image_raw')
        self.declare_parameter('dark_line', True)
        self.declare_parameter('threshold', 95)
        self.declare_parameter('min_line_pixels', 12)
        self.declare_parameter('sensor_height_m', 0.029)
        self.declare_parameter('horizontal_fov_rad', 1.57079633)

        self.dark_line = bool(self.get_parameter('dark_line').value)
        self.threshold = int(self.get_parameter('threshold').value)
        self.min_pixels = int(self.get_parameter('min_line_pixels').value)
        h_m = float(self.get_parameter('sensor_height_m').value)
        fov = float(self.get_parameter('horizontal_fov_rad').value)
        self.ground_width_m = 2.0 * h_m * math.tan(fov * 0.5)

        self.status_pub = self.create_publisher(String, 'perception/line/status', 10)
        self.detected_pub = self.create_publisher(Bool, 'perception/line/detected', 10)

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, str(self.get_parameter('image_topic').value), self._on_image, qos)
        self.get_logger().info(f'LineDetector ready (ground_width={self.ground_width_m*1000:.1f} mm)')

    def _to_gray(self, msg: Image) -> np.ndarray | None:
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        enc = msg.encoding.lower()
        if enc == 'rgb8':
            return cv2.cvtColor(arr.reshape(msg.height, msg.width, 3), cv2.COLOR_RGB2GRAY)
        if enc == 'bgr8':
            return cv2.cvtColor(arr.reshape(msg.height, msg.width, 3), cv2.COLOR_BGR2GRAY)
        if enc == 'mono8':
            return arr.reshape(msg.height, msg.width)
        return None

    def _on_image(self, msg: Image) -> None:
        gray = self._to_gray(msg)
        if gray is None or gray.size == 0:
            self.detected_pub.publish(Bool(data=False))
            self.status_pub.publish(String(data=json.dumps({'detected': False, 'reason': 'invalid_image'})))
            return

        h, w = gray.shape
        mask = (gray < self.threshold) if self.dark_line else (gray > self.threshold)
        ys, xs = np.where(mask)

        if len(xs) < self.min_pixels:
            self.detected_pub.publish(Bool(data=False))
            self.status_pub.publish(String(data=json.dumps({'detected': False, 'reason': 'line_not_found'})))
            return

        cx = float(np.mean(xs))
        norm_err = (cx - (w - 1) * 0.5) / max((w - 1) * 0.5, 1.0)
        lat_err_m = norm_err * (self.ground_width_m * 0.5)

        # Estimate heading error from top-half vs bottom-half centroids
        top_xs = xs[ys < h * 0.5]
        bot_xs = xs[ys >= h * 0.5]
        if len(top_xs) >= 3 and len(bot_xs) >= 3:
            dx = float(np.mean(top_xs) - np.mean(bot_xs))
            dy = float(h * 0.5)
            heading_err = math.atan2(dx, dy)
        else:
            heading_err = 0.0

        fill_ratio = len(xs) / float(h * w)
        confidence = max(0.0, min(1.0, len(xs) / max(float(self.min_pixels * 3), 1.0)))
        if fill_ratio > 0.85:
            confidence *= 0.3

        self.detected_pub.publish(Bool(data=True))
        self.status_pub.publish(String(data=json.dumps({
            'detected': True,
            'line_center_px': round(cx, 2),
            'lateral_error_norm': round(norm_err, 4),
            'lateral_error_m': round(lat_err_m, 5),
            'heading_error_rad': round(heading_err, 4),
            'confidence': round(confidence, 3),
        })))


def main() -> None:
    rclpy.init()
    node = LineDetector()
    stopping = False

    def _stop(_sig, _frame) -> None:
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
