#!/usr/bin/env python3
"""Colorize 32FC1 depth images into rgb8 /camera/depth/image_vis for RViz."""

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class DepthVisualizerNode(Node):
    def __init__(self):
        super().__init__('depth_visualizer')
        self.declare_parameter('min_depth', 0.15)
        self.declare_parameter('max_depth', 10.0)
        self.min_depth = float(self.get_parameter('min_depth').value)
        self.max_depth = float(self.get_parameter('max_depth').value)
        self.bridge = CvBridge()

        self.vis_pub = self.create_publisher(Image, 'camera/depth/image_vis', 10)
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Image, 'camera/depth/image_raw', self._on_depth, qos)
        self.get_logger().info('DepthVisualizerNode ready (camera/depth/image_raw -> camera/depth/image_vis)')

    def _on_depth(self, msg: Image):
        if self.vis_pub.get_subscription_count() == 0:
            return
        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='32FC1')
        clipped = np.nan_to_num(depth, nan=self.max_depth, posinf=self.max_depth, neginf=self.min_depth)
        clipped = np.clip(clipped, self.min_depth, self.max_depth)
        norm = (self.max_depth - clipped) / (self.max_depth - self.min_depth)
        vis_u8 = (norm * 255.0).astype(np.uint8)
        vis_bgr = cv2.applyColorMap(vis_u8, cv2.COLORMAP_TURBO)
        vis_rgb = cv2.cvtColor(vis_bgr, cv2.COLOR_BGR2RGB)
        vis_msg = Image()
        vis_msg.header = msg.header
        vis_msg.height, vis_msg.width = vis_rgb.shape[:2]
        vis_msg.encoding = 'rgb8'
        vis_msg.is_bigendian = 0
        vis_msg.step = vis_rgb.shape[1] * 3
        vis_msg.data = vis_rgb.tobytes()
        self.vis_pub.publish(vis_msg)


def main(args=None):
    rclpy.init(args=args)
    node = DepthVisualizerNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
