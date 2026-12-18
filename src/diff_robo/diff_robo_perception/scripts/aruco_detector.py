#!/usr/bin/env python3
"""ArUco marker detector and pose estimator using the center wide camera."""

from __future__ import annotations

import json
import math
import signal

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Bool, String


ARUCO_DICTS = {
    'DICT_4X4_50': cv2.aruco.DICT_4X4_50,
    'DICT_4X4_100': cv2.aruco.DICT_4X4_100,
    'DICT_5X5_50': cv2.aruco.DICT_5X5_50,
    'DICT_6X6_50': cv2.aruco.DICT_6X6_50,
}


def _rot_to_quat(R: np.ndarray) -> tuple[float, float, float, float]:
    """Convert a 3x3 rotation matrix to (x, y, z, w) quaternion."""
    trace = float(np.trace(R))
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (R[2, 1] - R[1, 2]) / s
        y = (R[0, 2] - R[2, 0]) / s
        z = (R[1, 0] - R[0, 1]) / s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = math.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        w = (R[2, 1] - R[1, 2]) / s
        x = 0.25 * s
        y = (R[0, 1] + R[1, 0]) / s
        z = (R[0, 2] + R[2, 0]) / s
    elif R[1, 1] > R[2, 2]:
        s = math.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        w = (R[0, 2] - R[2, 0]) / s
        x = (R[0, 1] + R[1, 0]) / s
        y = 0.25 * s
        z = (R[1, 2] + R[2, 1]) / s
    else:
        s = math.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        w = (R[1, 0] - R[0, 1]) / s
        x = (R[0, 2] + R[2, 0]) / s
        y = (R[1, 2] + R[2, 1]) / s
        z = 0.25 * s
    norm = math.sqrt(x * x + y * y + z * z + w * w) or 1.0
    return (x / norm, y / norm, z / norm, w / norm)


class ArucoDetector(Node):
    """Detects ArUco markers, validates calibration & reprojection, and publishes pose/status."""

    def __init__(self) -> None:
        super().__init__('aruco_detector')
        self.declare_parameter('dictionary', 'DICT_4X4_50')
        self.declare_parameter('target_marker_id', 0)
        self.declare_parameter('marker_size_m', 0.075)
        self.declare_parameter('image_topic', 'camera/center/image_raw')
        self.declare_parameter('camera_info_topic', 'camera/center/camera_info')
        self.declare_parameter('optical_frame', 'camera_center_optical_frame')
        self.declare_parameter('max_reprojection_error_px', 3.0)
        self.declare_parameter('max_image_age_sec', 1.0)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('robot_namespace', '')

        dict_name = str(self.get_parameter('dictionary').value)
        if dict_name not in ARUCO_DICTS:
            raise ValueError(f'Unsupported ArUco dictionary: {dict_name}')
        self.target_id = int(self.get_parameter('target_marker_id').value)
        self.marker_size = float(self.get_parameter('marker_size_m').value)
        self.max_reproj_px = float(self.get_parameter('max_reprojection_error_px').value)
        self.max_age_sec = float(self.get_parameter('max_image_age_sec').value)
        self.publish_debug = bool(self.get_parameter('publish_debug_image').value)
        ns = str(self.get_parameter('robot_namespace').value).strip('/')
        base_frame = str(self.get_parameter('optical_frame').value).lstrip('/')
        self.optical_frame = f'{ns}/{base_frame}' if ns and not base_frame.startswith(f'{ns}/') else base_frame

        aruco_dict = cv2.aruco.getPredefinedDictionary(ARUCO_DICTS[dict_name])
        params = cv2.aruco.DetectorParameters()
        params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = cv2.aruco.ArucoDetector(aruco_dict, params)

        half = self.marker_size / 2.0
        self.obj_pts = np.array([
            [-half, half, 0.0],
            [half, half, 0.0],
            [half, -half, 0.0],
            [-half, -half, 0.0],
        ], dtype=np.float64)

        self.camera_matrix = None
        self.dist_coeffs = None
        self.cal_size = None
        self.last_stamp_ns = -1

        self.pose_pub = self.create_publisher(PoseStamped, 'perception/aruco/pose', 10)
        self.status_pub = self.create_publisher(String, 'perception/aruco/status', 10)
        self.detected_pub = self.create_publisher(Bool, 'perception/aruco/detected', 10)
        self.debug_pub = self.create_publisher(Image, 'perception/aruco/debug_image', 5)

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(CameraInfo, str(self.get_parameter('camera_info_topic').value), self._on_info, qos)
        self.create_subscription(Image, str(self.get_parameter('image_topic').value), self._on_image, qos)
        self.get_logger().info(f'ArucoDetector ready (dict={dict_name}, id={self.target_id}, size={self.marker_size}m)')

    def _on_info(self, msg: CameraInfo) -> None:
        k = np.array(msg.k, dtype=np.float64).reshape(3, 3)
        if k[0, 0] <= 0.0 or k[1, 1] <= 0.0 or msg.width <= 0 or msg.height <= 0:
            return
        self.camera_matrix = k
        self.dist_coeffs = np.array(msg.d if len(msg.d) >= 4 else [0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float64)
        self.cal_size = (int(msg.width), int(msg.height))

    def _decode_bgr(self, msg: Image) -> np.ndarray | None:
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        enc = msg.encoding.lower()
        if enc == 'rgb8':
            return cv2.cvtColor(arr.reshape(msg.height, msg.width, 3), cv2.COLOR_RGB2BGR)
        if enc == 'bgr8':
            return arr.reshape(msg.height, msg.width, 3).copy()
        if enc == 'mono8':
            return cv2.cvtColor(arr.reshape(msg.height, msg.width), cv2.COLOR_GRAY2BGR)
        return None

    def _publish_status(self, detected: bool, reason: str, stamp_msg, **extra) -> None:
        self.detected_pub.publish(Bool(data=detected))
        payload = {
            'detected': detected,
            'target_marker_id': self.target_id,
            'reason': reason,
            'stamp_sec': int(stamp_msg.sec) + int(stamp_msg.nanosec) * 1e-9,
        }
        payload.update(extra)
        self.status_pub.publish(String(data=json.dumps(payload)))

    def _on_image(self, msg: Image) -> None:
        stamp_ns = int(msg.header.stamp.sec) * 1_000_000_000 + int(msg.header.stamp.nanosec)
        if stamp_ns > 0:
            if stamp_ns < self.last_stamp_ns:
                self._publish_status(False, 'non_monotonic_timestamp', msg.header.stamp)
                return
            self.last_stamp_ns = stamp_ns
            now_ns = self.get_clock().now().nanoseconds
            if now_ns > 0 and (now_ns - stamp_ns) * 1e-9 > self.max_age_sec:
                self._publish_status(False, 'stale_image', msg.header.stamp)
                return

        if self.camera_matrix is None:
            self._publish_status(False, 'waiting_for_camera_info', msg.header.stamp)
            return
        if self.cal_size != (int(msg.width), int(msg.height)):
            self._publish_status(False, 'calibration_size_mismatch', msg.header.stamp)
            return

        bgr = self._decode_bgr(msg)
        if bgr is None:
            self._publish_status(False, f'unsupported_encoding:{msg.encoding}', msg.header.stamp)
            return

        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self.detector.detectMarkers(gray)

        detected = False
        reason = 'marker_not_found'
        extra = {}

        if ids is not None and len(ids) > 0:
            flat_ids = [int(i) for i in ids.flatten()]
            if self.target_id in flat_ids:
                idx = flat_ids.index(self.target_id)
                img_pts = corners[idx].reshape(4, 2).astype(np.float64)
                ok, rvec, tvec = cv2.solvePnP(
                    self.obj_pts, img_pts, self.camera_matrix, self.dist_coeffs, flags=cv2.SOLVEPNP_IPPE_SQUARE
                )
                if ok and np.all(np.isfinite(rvec)) and np.all(np.isfinite(tvec)) and float(tvec[2, 0]) > 0.02:
                    proj, _ = cv2.projectPoints(self.obj_pts, rvec, tvec, self.camera_matrix, self.dist_coeffs)
                    reproj_err = float(np.mean(np.linalg.norm(proj.reshape(4, 2) - img_pts, axis=1)))
                    if reproj_err <= self.max_reproj_px:
                        R, _ = cv2.Rodrigues(rvec)
                        qx, qy, qz, qw = _rot_to_quat(R)
                        dist = float(np.linalg.norm(tvec))
                        area = float(cv2.contourArea(img_pts.astype(np.float32)))
                        conf = max(0.0, min(1.0, (1.0 - reproj_err / max(self.max_reproj_px, 1e-3)) * min(1.0, area / 900.0 + 0.3)))

                        pose_msg = PoseStamped()
                        pose_msg.header.stamp = msg.header.stamp
                        pose_msg.header.frame_id = msg.header.frame_id or self.optical_frame
                        pose_msg.pose.position.x = float(tvec[0, 0])
                        pose_msg.pose.position.y = float(tvec[1, 0])
                        pose_msg.pose.position.z = float(tvec[2, 0])
                        pose_msg.pose.orientation.x = qx
                        pose_msg.pose.orientation.y = qy
                        pose_msg.pose.orientation.z = qz
                        pose_msg.pose.orientation.w = qw
                        self.pose_pub.publish(pose_msg)

                        detected = True
                        reason = 'ok'
                        extra = {
                            'confidence': round(conf, 3),
                            'reprojection_error_px': round(reproj_err, 3),
                            'distance_m': round(dist, 4),
                            'lateral_offset_m': round(float(tvec[0, 0]), 4),
                            'forward_z_m': round(float(tvec[2, 0]), 4),
                            'yaw_rad': round(math.atan2(float(tvec[0, 0]), float(tvec[2, 0])), 4),
                        }
                        if self.publish_debug and self.debug_pub.get_subscription_count() > 0:
                            cv2.aruco.drawDetectedMarkers(bgr, [corners[idx]], np.array([[self.target_id]]))
                            cv2.drawFrameAxes(bgr, self.camera_matrix, self.dist_coeffs, rvec, tvec, self.marker_size * 0.5)
                    else:
                        reason = 'reprojection_error_exceeded'
                        extra = {'reprojection_error_px': round(reproj_err, 3)}
                else:
                    reason = 'pnp_failed'
            else:
                reason = f'wrong_marker_ids:{flat_ids}'

        self._publish_status(detected, reason, msg.header.stamp, **extra)

        if self.publish_debug and self.debug_pub.get_subscription_count() > 0:
            dbg = Image()
            dbg.header = msg.header
            dbg.height, dbg.width = bgr.shape[:2]
            dbg.encoding = 'bgr8'
            dbg.step = dbg.width * 3
            dbg.data = bgr.tobytes()
            self.debug_pub.publish(dbg)


def main() -> None:
    rclpy.init()
    node = ArucoDetector()
    stop_requested = False

    def _stop(_sig, _frame) -> None:
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    try:
        while rclpy.ok() and not stop_requested:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
