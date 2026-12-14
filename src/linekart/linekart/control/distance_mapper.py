import math
import os
from ament_index_python.packages import get_package_share_directory
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
)
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import Trigger


ROBOT_NAMESPACES = ['lk01', 'lk02', 'lk03', 'lk04']
SENSOR_OFFSET_X = 0.155  # distance_link offset ahead of base_footprint (m)


class DistanceMapper(Node):
    """Builds, persists, and preloads a per-world 2D OccupancyGrid (/map) from distance sensors."""

    def __init__(self):
        super().__init__('distance_mapper')

        self.declare_parameter('num_bots', 1)
        self.declare_parameter('world', 'factory_dual_lane')
        self.declare_parameter('resolution', 0.05)
        self.declare_parameter('origin_x', -9.0)
        self.declare_parameter('origin_y', -8.0)
        self.declare_parameter('width_m', 19.0)
        self.declare_parameter('height_m', 13.0)
        self.declare_parameter('publish_hz', 2.0)
        self.declare_parameter('autosave_sec', 10.0)

        raw_world = str(self.get_parameter('world').value)
        self.world_name = os.path.splitext(os.path.basename(raw_world))[0] or 'default'

        self.res = float(self.get_parameter('resolution').value)
        self.origin_x = float(self.get_parameter('origin_x').value)
        self.origin_y = float(self.get_parameter('origin_y').value)
        self.width = int(round(float(self.get_parameter('width_m').value) / self.res))
        self.height = int(round(float(self.get_parameter('height_m').value) / self.res))

        self.share_maps_dir = os.path.join(get_package_share_directory('linekart'), 'maps')
        src_maps = '/home/hitesh/linekart_ws/src/linekart/maps'
        self.src_maps_dir = src_maps if os.path.isdir(src_maps) else None

        self.log_odds = np.zeros((self.height, self.width), dtype=np.float32)
        self._load_map()

        self.poses: dict[str, tuple[float, float, float]] = {}

        map_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        scan_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.map_pub = self.create_publisher(OccupancyGrid, '/map', map_qos)
        self.save_srv = self.create_service(Trigger, '/distance_mapper/save_map', self._save_srv_cb)

        num_bots = max(1, min(len(ROBOT_NAMESPACES), int(self.get_parameter('num_bots').value)))
        for ns in ROBOT_NAMESPACES[:num_bots]:
            self.create_subscription(
                Odometry, f'/{ns}/odom', lambda m, n=ns: self._odom_cb(n, m), 10
            )
            self.create_subscription(
                LaserScan, f'/{ns}/scan', lambda m, n=ns: self._scan_cb(n, m), scan_qos
            )

        hz = max(0.5, float(self.get_parameter('publish_hz').value))
        self.timer = self.create_timer(1.0 / hz, self._publish_map)
        autosave_sec = float(self.get_parameter('autosave_sec').value)
        if autosave_sec > 0.0:
            self.save_timer = self.create_timer(autosave_sec, self.save_map)

        self.get_logger().info(
            f'DistanceMapper [{self.world_name}] started for {num_bots} bot(s) '
            f'({self.width}x{self.height} @ {self.res}m)'
        )

    def _load_map(self) -> None:
        candidates = []
        if self.src_maps_dir:
            candidates.append(os.path.join(self.src_maps_dir, f'{self.world_name}.pgm'))
        candidates.append(os.path.join(self.share_maps_dir, f'{self.world_name}.pgm'))

        for pgm_path in candidates:
            if os.path.isfile(pgm_path):
                img = cv2.imread(pgm_path, cv2.IMREAD_GRAYSCALE)
                if img is not None and img.shape == (self.height, self.width):
                    flipped = np.flipud(img)
                    self.log_odds[flipped >= 230] = -2.0  # free
                    self.log_odds[flipped <= 50] = 2.0    # occupied
                    self.get_logger().info(f'Preloaded saved map from {pgm_path}')
                    return

    def save_map(self) -> str | None:
        pgm = np.full((self.height, self.width), 205, dtype=np.uint8)  # unknown
        pgm[self.log_odds <= -0.15] = 254  # free (white)
        pgm[self.log_odds >= 0.35] = 0     # occupied (black)
        pgm_flipped = np.flipud(pgm)

        yaml_text = (
            f'image: {self.world_name}.pgm\n'
            f'mode: trinary\n'
            f'resolution: {self.res}\n'
            f'origin: [{self.origin_x}, {self.origin_y}, 0.0]\n'
            f'negate: 0\n'
            f'occupied_thresh: 0.65\n'
            f'free_thresh: 0.25\n'
        )

        saved_path = None
        for directory in [self.src_maps_dir, self.share_maps_dir]:
            if directory and os.path.isdir(os.path.dirname(directory)):
                os.makedirs(directory, exist_ok=True)
                pgm_path = os.path.join(directory, f'{self.world_name}.pgm')
                yaml_path = os.path.join(directory, f'{self.world_name}.yaml')
                cv2.imwrite(pgm_path, pgm_flipped)
                with open(yaml_path, 'w') as f:
                    f.write(yaml_text)
                saved_path = pgm_path
        return saved_path

    def _save_srv_cb(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        path = self.save_map()
        res.success = path is not None
        res.message = f'Saved map to {path}' if path else 'Failed to save map'
        return res

    def _odom_cb(self, ns: str, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.poses[ns] = (p.x, p.y, yaw)

    def _scan_cb(self, ns: str, msg: LaserScan) -> None:
        if ns not in self.poses:
            return
        rx, ry, ryaw = self.poses[ns]
        sx = rx + SENSOR_OFFSET_X * math.cos(ryaw)
        sy = ry + SENSOR_OFFSET_X * math.sin(ryaw)

        step = self.res * 0.75
        for i, r in enumerate(msg.ranges):
            if math.isnan(r) or r < msg.range_min:
                continue
            hit = math.isfinite(r) and r < (msg.range_max - 0.05)
            r_use = min(r, msg.range_max) if math.isfinite(r) else msg.range_max
            angle = ryaw + msg.angle_min + i * msg.angle_increment
            ca, sa = math.cos(angle), math.sin(angle)

            dists = np.arange(0.0, max(0.0, r_use - self.res * 0.5), step)
            if len(dists) > 0:
                gx = np.floor((sx + dists * ca - self.origin_x) / self.res).astype(np.int32)
                gy = np.floor((sy + dists * sa - self.origin_y) / self.res).astype(np.int32)
                valid = (gx >= 0) & (gx < self.width) & (gy >= 0) & (gy < self.height)
                self.log_odds[gy[valid], gx[valid]] -= 0.15

            if hit:
                hx = int(math.floor((sx + r_use * ca - self.origin_x) / self.res))
                hy = int(math.floor((sy + r_use * sa - self.origin_y) / self.res))
                if 0 <= hx < self.width and 0 <= hy < self.height:
                    self.log_odds[hy, hx] += 0.65

        np.clip(self.log_odds, -4.0, 4.0, out=self.log_odds)

    def _publish_map(self) -> None:
        grid = OccupancyGrid()
        grid.header.stamp = self.get_clock().now().to_msg()
        grid.header.frame_id = 'map'
        grid.info.resolution = self.res
        grid.info.width = self.width
        grid.info.height = self.height
        grid.info.origin.position.x = self.origin_x
        grid.info.origin.position.y = self.origin_y
        grid.info.origin.orientation.w = 1.0

        data = np.full((self.height, self.width), -1, dtype=np.int8)
        data[self.log_odds <= -0.15] = 0
        data[self.log_odds >= 0.35] = 100
        grid.data = data.ravel().tolist()
        self.map_pub.publish(grid)


def main(args=None):
    rclpy.init(args=args)
    node = DistanceMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_map()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
