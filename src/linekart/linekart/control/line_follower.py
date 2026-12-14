import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Header
from std_srvs.srv import Trigger


class LineFollower(Node):
    """Camera-based PID line follower for the linekart differential-drive robot."""

    def __init__(self):
        super().__init__('line_follower')

        # Declare tunable parameters
        self.declare_parameter('kp', 1.2)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.25)
        self.declare_parameter('max_linear_vel', 0.35)
        self.declare_parameter('min_linear_vel', 0.10)
        self.declare_parameter('max_angular_vel', 1.5)
        self.declare_parameter('speed_turn_gain', 0.75)
        self.declare_parameter('search_angular_vel', 0.5)
        self.declare_parameter('lost_timeout_sec', 3.0)
        self.declare_parameter('black_threshold', 65)
        self.declare_parameter('roi_top_ratio', 0.55)
        self.declare_parameter('roi_bottom_ratio', 0.95)
        self.declare_parameter('min_contour_area', 150.0)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('path_min_dist', 0.02)
        self.declare_parameter('max_path_poses', 5000)

        self.prev_error = 0.0
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = None
        self.lost_since = None
        self.path_msg = Path()
        self.last_path_xy: tuple[float, float] | None = None

        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.debug_pub = self.create_publisher(Image, '/line_follower/debug_image', 1)
        self.path_pub = self.create_publisher(Path, '/line_follower/path', 10)
        self.image_sub = self.create_subscription(
            CompressedImage,
            '/camera/image_raw/compressed',
            self._image_callback,
            image_qos,
        )
        self.odom_sub = self.create_subscription(
            Odometry,
            '/odometry/filtered',
            self._odom_callback,
            10,
        )
        self.clear_path_srv = self.create_service(
            Trigger,
            '/line_follower/clear_path',
            self._clear_path_callback,
        )
        self.add_on_set_parameters_callback(self._on_param_change)

        self.get_logger().info('LineFollower node started, waiting for /camera/image_raw/compressed...')

    def _on_param_change(self, params) -> SetParametersResult:
        for param in params:
            self.get_logger().info(f'Updated {param.name} = {param.value}')
        return SetParametersResult(successful=True)

    def _clear_path_callback(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self.path_msg.poses.clear()
        self.last_path_xy = None
        self.path_pub.publish(self.path_msg)
        res.success = True
        res.message = 'Cleared recorded path'
        return res

    def _odom_callback(self, msg: Odometry) -> None:
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        min_dist = float(self.get_parameter('path_min_dist').value)

        if self.last_path_xy is not None:
            dx = x - self.last_path_xy[0]
            dy = y - self.last_path_xy[1]
            if math.hypot(dx, dy) < min_dist:
                return

        pose = PoseStamped()
        pose.header = msg.header
        pose.pose = msg.pose.pose

        self.path_msg.header = msg.header
        self.path_msg.poses.append(pose)

        max_poses = int(self.get_parameter('max_path_poses').value)
        if max_poses > 0 and len(self.path_msg.poses) > max_poses:
            self.path_msg.poses = self.path_msg.poses[-max_poses:]

        self.last_path_xy = (x, y)
        self.path_pub.publish(self.path_msg)

    def _compressed_to_bgr(self, msg: CompressedImage) -> np.ndarray | None:
        buf = np.frombuffer(msg.data, dtype=np.uint8)
        img = cv2.imdecode(buf, cv2.IMREAD_COLOR)
        if img is None:
            self.get_logger().warn('Failed to decode CompressedImage', throttle_duration_sec=5.0)
        return img

    def _bgr_to_imgmsg(self, bgr: np.ndarray, header: Header) -> Image:
        msg = Image()
        msg.header = header
        msg.height, msg.width = bgr.shape[:2]
        msg.encoding = 'bgr8'
        msg.is_bigendian = 0
        msg.step = msg.width * 3
        msg.data = bgr.tobytes()
        return msg

    def _image_callback(self, msg: CompressedImage) -> None:
        frame = self._compressed_to_bgr(msg)
        if frame is None:
            return
        height, width = frame.shape[:2]

        roi_top = int(height * self.get_parameter('roi_top_ratio').value)
        roi_bottom = int(height * self.get_parameter('roi_bottom_ratio').value)
        roi_top = max(0, min(roi_top, height - 1))
        roi_bottom = max(roi_top + 1, min(roi_bottom, height))

        roi = frame[roi_top:roi_bottom, :]
        gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)

        thresh_val = int(self.get_parameter('black_threshold').value)
        _, mask = cv2.threshold(blurred, thresh_val, 255, cv2.THRESH_BINARY_INV)

        kernel = np.ones((3, 3), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        min_area = float(self.get_parameter('min_contour_area').value)
        valid_contours = [c for c in contours if cv2.contourArea(c) >= min_area]

        now_sec = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.0
        if self.last_time is not None:
            dt = now_sec - self.last_time
        self.last_time = now_sec

        twist = Twist()
        cx_global = None
        cy_global = None

        if valid_contours:
            largest = max(valid_contours, key=cv2.contourArea)
            moments = cv2.moments(largest)
            if moments['m00'] > 0:
                cx = moments['m10'] / moments['m00']
                cy = moments['m01'] / moments['m00']
                cx_global = int(cx)
                cy_global = int(cy) + roi_top

                # Normalized lateral error in [-1, 1]; positive means line is to the right
                error = (cx - (width / 2.0)) / (width / 2.0)

                kp = float(self.get_parameter('kp').value)
                ki = float(self.get_parameter('ki').value)
                kd = float(self.get_parameter('kd').value)
                max_lin = float(self.get_parameter('max_linear_vel').value)
                min_lin = float(self.get_parameter('min_linear_vel').value)
                max_ang = float(self.get_parameter('max_angular_vel').value)
                turn_gain = float(self.get_parameter('speed_turn_gain').value)

                if 0.0 < dt < 0.5:
                    self.integral = max(-1.0, min(1.0, self.integral + error * dt))
                    derivative = (error - self.prev_error) / dt
                else:
                    derivative = 0.0

                angular_z = -(kp * error + ki * self.integral + kd * derivative)
                angular_z = max(-max_ang, min(max_ang, angular_z))

                linear_x = max_lin * (1.0 - turn_gain * abs(error))
                linear_x = max(min_lin, min(max_lin, linear_x))

                twist.linear.x = float(linear_x)
                twist.angular.z = float(angular_z)

                self.prev_error = error
                self.last_error = error
                self.lost_since = None
        else:
            if self.lost_since is None:
                self.lost_since = now_sec
            lost_elapsed = now_sec - self.lost_since
            lost_timeout = float(self.get_parameter('lost_timeout_sec').value)
            search_ang = float(self.get_parameter('search_angular_vel').value)

            if lost_elapsed < lost_timeout and abs(self.last_error) > 1e-3:
                twist.linear.x = 0.0
                twist.angular.z = -math.copysign(search_ang, self.last_error)
            else:
                twist.linear.x = 0.0
                twist.angular.z = 0.0

        self.cmd_pub.publish(twist)

        if self.get_parameter('publish_debug_image').value:
            self._publish_debug(frame, msg.header, roi_top, roi_bottom, cx_global, cy_global, twist)

    def _publish_debug(
        self,
        frame: np.ndarray,
        header: Header,
        roi_top: int,
        roi_bottom: int,
        cx: int | None,
        cy: int | None,
        twist: Twist,
    ) -> None:
        debug = frame.copy()
        width = debug.shape[1]
        cv2.rectangle(debug, (0, roi_top), (width - 1, roi_bottom), (255, 200, 0), 2)
        cv2.line(debug, (width // 2, roi_top), (width // 2, roi_bottom), (200, 200, 200), 1)

        if cx is not None and cy is not None:
            cv2.circle(debug, (cx, cy), 8, (0, 255, 0), -1)
            status = f'v={twist.linear.x:.2f} w={twist.angular.z:.2f}'
            color = (0, 255, 0)
        else:
            status = 'LINE LOST'
            color = (0, 0, 255)

        cv2.putText(debug, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, 2)
        self.debug_pub.publish(self._bgr_to_imgmsg(debug, header))

    def stop_robot(self) -> None:
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
