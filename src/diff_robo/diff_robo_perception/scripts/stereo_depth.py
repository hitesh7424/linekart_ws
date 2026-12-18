#!/usr/bin/env python3
"""Compute metric depth (32FC1) from synchronized stereo camera topics."""

import cv2
import message_filters
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


class StereoDepthNode(Node):
    def __init__(self):
        super().__init__('stereo_depth')
        self.declare_parameter('robot_namespace', '')
        self.declare_parameter('baseline', 0.052)
        self.declare_parameter('num_disparities', 128)
        self.declare_parameter('block_size', 7)
        self.declare_parameter('min_depth', 0.15)
        self.declare_parameter('max_depth', 10.0)

        ns = self.get_parameter('robot_namespace').get_parameter_value().string_value.strip().strip('/')
        prefix = f'/{ns}' if ns else ''

        self.baseline = float(self.get_parameter('baseline').value)
        self.min_depth = float(self.get_parameter('min_depth').value)
        self.max_depth = float(self.get_parameter('max_depth').value)
        num_disp = max(16, (int(self.get_parameter('num_disparities').value) // 16) * 16)
        bsize = int(self.get_parameter('block_size').value)
        if bsize % 2 == 0:
            bsize += 1

        self.bridge = CvBridge()
        self.left_info = None
        self.fx = None

        self.matcher = cv2.StereoSGBM_create(
            minDisparity=0,
            numDisparities=num_disp,
            blockSize=bsize,
            P1=8 * bsize * bsize,
            P2=32 * bsize * bsize,
            disp12MaxDiff=1,
            uniquenessRatio=10,
            speckleWindowSize=100,
            speckleRange=32,
        )

        self.depth_pub = self.create_publisher(Image, f'{prefix}/camera/depth/image_raw', 10)
        self.info_pub = self.create_publisher(CameraInfo, f'{prefix}/camera/depth/camera_info', 10)
        self.vis_pub = self.create_publisher(Image, f'{prefix}/camera/depth/image_vis', 10)

        self.create_subscription(CameraInfo, f'{prefix}/camera/left/camera_info', self._on_info, 10)

        sub_left = message_filters.Subscriber(self, Image, f'{prefix}/camera/left/image_raw')
        sub_right = message_filters.Subscriber(self, Image, f'{prefix}/camera/right/image_raw')
        self.sync = message_filters.ApproximateTimeSynchronizer([sub_left, sub_right], queue_size=5, slop=0.05)
        self.sync.registerCallback(self._on_stereo)

        self.get_logger().info(
            f'StereoDepthNode listening on {prefix}/camera/{{left,right}}/image_raw '
            f'(baseline={self.baseline:.3f} m)'
        )

    def _on_info(self, msg: CameraInfo):
        self.left_info = msg
        if msg.k[0] > 0.0:
            self.fx = float(msg.k[0])

    def _on_stereo(self, left_msg: Image, right_msg: Image):
        if self.fx is None or self.left_info is None:
            return

        left_gray = self.bridge.imgmsg_to_cv2(left_msg, desired_encoding='mono8')
        right_gray = self.bridge.imgmsg_to_cv2(right_msg, desired_encoding='mono8')

        disp = self.matcher.compute(left_gray, right_gray).astype(np.float32) / 16.0
        depth = np.full(disp.shape, np.nan, dtype=np.float32)

        valid = disp > 0.5
        depth[valid] = (self.fx * self.baseline) / disp[valid]
        depth[(depth < self.min_depth) | (depth > self.max_depth)] = np.nan

        depth_msg = self.bridge.cv2_to_imgmsg(depth, encoding='32FC1')
        depth_msg.header = left_msg.header
        self.depth_pub.publish(depth_msg)

        info_msg = self.left_info
        info_msg.header = left_msg.header
        self.info_pub.publish(info_msg)

        if self.vis_pub.get_subscription_count() > 0:
            clipped = np.nan_to_num(depth, nan=self.max_depth, posinf=self.max_depth, neginf=self.min_depth)
            norm = np.clip((self.max_depth - clipped) / (self.max_depth - self.min_depth), 0.0, 1.0)
            vis_u8 = (norm * 255.0).astype(np.uint8)
            vis_bgr = cv2.applyColorMap(vis_u8, cv2.COLORMAP_TURBO)
            vis_rgb = cv2.cvtColor(vis_bgr, cv2.COLOR_BGR2RGB)
            vis_msg = Image()
            vis_msg.header = left_msg.header
            vis_msg.height, vis_msg.width = vis_rgb.shape[:2]
            vis_msg.encoding = 'rgb8'
            vis_msg.is_bigendian = 0
            vis_msg.step = vis_rgb.shape[1] * 3
            vis_msg.data = vis_rgb.tobytes()
            self.vis_pub.publish(vis_msg)


def main(args=None):
    rclpy.init(args=args)
    node = StereoDepthNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
