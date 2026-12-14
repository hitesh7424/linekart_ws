import heapq
import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import SetParametersResult
from sensor_msgs.msg import BatteryState, CompressedImage, Image
from std_msgs.msg import Header, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from linekart.control.pendant import Pendant


# Graph nodes (x, y) on the dual-lane factory floor
GRAPH_NODES: dict[str, tuple[float, float]] = {
    # Outer clockwise loop
    'o_nw': (-5.4, 0.0),
    'o_t_m4': (-4.0, 0.0),
    'o_t_m2': (-2.0, 0.0),
    'o_t_0': (0.0, 0.0),
    'o_t_2': (2.0, 0.0),
    'o_t_4': (4.0, 0.0),
    'o_ne': (6.6, 0.0),
    'o_e': (6.6, -2.2),
    'o_se': (6.6, -4.4),
    'o_b_4': (4.0, -4.4),
    'o_b_2': (2.0, -4.4),
    'o_b_0': (0.0, -4.4),
    'o_b_m2': (-2.0, -4.4),
    'o_b_m4': (-4.0, -4.4),
    'o_sw': (-5.4, -4.4),
    'o_w': (-5.4, -2.2),
    # Inner counter-clockwise loop
    'i_nw': (-4.8, -0.6),
    'i_t_m4': (-4.0, -0.6),
    'i_t_m2': (-2.0, -0.6),
    'i_chg1': (-1.0, -0.6),
    'i_t_0': (0.0, -0.6),
    'i_chg2': (1.0, -0.6),
    'i_t_2': (2.0, -0.6),
    'i_t_4': (4.0, -0.6),
    'i_ne': (6.0, -0.6),
    'i_e': (6.0, -2.2),
    'i_se': (6.0, -3.8),
    'i_b_4': (4.0, -3.8),
    'i_b_2': (2.0, -3.8),
    'i_chg4': (1.0, -3.8),
    'i_b_0': (0.0, -3.8),
    'i_chg3': (-1.0, -3.8),
    'i_b_m2': (-2.0, -3.8),
    'i_b_m4': (-4.0, -3.8),
    'i_sw': (-4.8, -3.8),
    'i_w': (-4.8, -2.2),
    # Center cross-aisle + 4 off-lane charging bays
    'c_mid': (0.0, -2.2),
    'chg_bay_1': (-1.0, -1.25),
    'chg_bay_2': (1.0, -1.25),
    'chg_bay_3': (-1.0, -3.15),
    'chg_bay_4': (1.0, -3.15),
}

# Directed adjacency list: outer = clockwise, inner = counter-clockwise, crossovers = bidirectional
def _build_edges() -> dict[str, list[tuple[str, float]]]:
    adj: dict[str, list[tuple[str, float]]] = {k: [] for k in GRAPH_NODES}

    def add_edge(u: str, v: str, bidir: bool = False) -> None:
        x1, y1 = GRAPH_NODES[u]
        x2, y2 = GRAPH_NODES[v]
        dist = math.hypot(x2 - x1, y2 - y1)
        adj[u].append((v, dist))
        if bidir:
            adj[v].append((u, dist))

    outer_cw = [
        'o_nw', 'o_t_m4', 'o_t_m2', 'o_t_0', 'o_t_2', 'o_t_4', 'o_ne',
        'o_e', 'o_se', 'o_b_4', 'o_b_2', 'o_b_0', 'o_b_m2', 'o_b_m4',
        'o_sw', 'o_w', 'o_nw',
    ]
    for a, b in zip(outer_cw, outer_cw[1:]):
        add_edge(a, b, bidir=False)

    inner_ccw = [
        'i_nw', 'i_w', 'i_sw', 'i_b_m4', 'i_b_m2', 'i_chg3', 'i_b_0', 'i_chg4',
        'i_b_2', 'i_b_4', 'i_se', 'i_e', 'i_ne', 'i_t_4', 'i_t_2', 'i_chg2',
        'i_t_0', 'i_chg1', 'i_t_m2', 'i_t_m4', 'i_nw',
    ]
    for a, b in zip(inner_ccw, inner_ccw[1:]):
        add_edge(a, b, bidir=False)

    # 12 lane-switch crossovers + center aisle
    for u, v in [
        ('o_t_m4', 'i_t_m4'), ('o_t_m2', 'i_t_m2'), ('o_t_0', 'i_t_0'),
        ('o_t_2', 'i_t_2'), ('o_t_4', 'i_t_4'),
        ('o_b_m4', 'i_b_m4'), ('o_b_m2', 'i_b_m2'), ('o_b_0', 'i_b_0'),
        ('o_b_2', 'i_b_2'), ('o_b_4', 'i_b_4'),
        ('o_w', 'i_w'), ('o_e', 'i_e'),
        ('i_t_0', 'c_mid'), ('c_mid', 'i_b_0'),
        ('i_chg1', 'chg_bay_1'), ('i_chg2', 'chg_bay_2'),
        ('i_chg3', 'chg_bay_3'), ('i_chg4', 'chg_bay_4'),
    ]:
        add_edge(u, v, bidir=True)

    return adj


GRAPH_EDGES = _build_edges()

FACTORY_STATIONS: dict[str, str] = {
    'raw_material': 'o_t_m4',
    'assembly': 'o_t_0',
    'quality_check': 'o_t_4',
    'packaging': 'o_e',
    'finished_goods': 'o_b_2',
    'charging_1': 'chg_bay_1',
    'charging_2': 'chg_bay_2',
    'charging_3': 'chg_bay_3',
    'charging_4': 'chg_bay_4',
    'charging': 'c_mid',
    'maintenance': 'i_b_m2',
    'loading_dock': 'o_w',
}


def dijkstra_shortest_path(start_node: str, goal_node: str) -> list[str]:
    """Compute shortest node sequence from start_node to goal_node on the directed lane graph."""
    if start_node == goal_node:
        return [start_node]
    pq: list[tuple[float, str]] = [(0.0, start_node)]
    dist: dict[str, float] = {start_node: 0.0}
    parent: dict[str, str] = {}

    while pq:
        d, u = heapq.heappop(pq)
        if d > dist.get(u, float('inf')):
            continue
        if u == goal_node:
            break
        for v, w in GRAPH_EDGES[u]:
            nd = d + w
            if nd < dist.get(v, float('inf')):
                dist[v] = nd
                parent[v] = u
                heapq.heappush(pq, (nd, v))

    if goal_node not in parent:
        return []
    path = [goal_node]
    cur = goal_node
    while cur != start_node:
        cur = parent[cur]
        path.append(cur)
    path.reverse()
    return path


class LineFollower(Node):
    """Dual-lane shortest-path (Dijkstra) + camera PID line follower."""

    def __init__(self):
        super().__init__('line_follower')

        self.declare_parameter('kp', 1.2)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.25)
        self.declare_parameter('max_linear_vel', 0.35)
        self.declare_parameter('min_linear_vel', 0.12)
        self.declare_parameter('max_angular_vel', 1.5)
        self.declare_parameter('speed_turn_gain', 0.70)
        self.declare_parameter('search_angular_vel', 0.5)
        self.declare_parameter('lost_timeout_sec', 3.0)
        self.declare_parameter('black_threshold', 65)
        self.declare_parameter('roi_top_ratio', 0.55)
        self.declare_parameter('roi_bottom_ratio', 0.95)
        self.declare_parameter('min_contour_area', 150.0)
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('path_min_dist', 0.02)
        self.declare_parameter('max_path_poses', 5000)
        self.declare_parameter('goal_tolerance', 0.30)
        self.declare_parameter('waypoint_radius', 0.35)
        self.declare_parameter('odom_topic', 'odometry/filtered')
        self.declare_parameter('rviz_goal_topic', '/goal_pose')
        self.declare_parameter('home_station', 'charging_1')
        self.declare_parameter('battery_runtime_sec', 120.0)
        self.declare_parameter('low_battery_threshold', 20.0)
        self.declare_parameter('charge_rate_per_sec', 10.0)
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('start_yaw', 0.0)

        self.prev_error = 0.0
        self.integral = 0.0
        self.last_error = 0.0
        self.last_time = None
        self.lost_since = None
        self.path_msg = Path()
        self.last_path_xy: tuple[float, float] | None = None
        self.current_xy: tuple[float, float] = (
            float(self.get_parameter('start_x').value),
            float(self.get_parameter('start_y').value),
        )
        self.current_yaw: float = float(self.get_parameter('start_yaw').value)

        self.active_goal_name: str | None = None
        self.route: list[str] = []
        self.route_idx: int = 0
        self.battery_pct: float = 100.0
        self.is_moving: bool = False
        self.auto_charging: bool = False
        self.ir_error: float | None = None
        self.ir_stamp_sec: float = 0.0

        image_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.pendant = Pendant(self)
        self.debug_pub = self.create_publisher(Image, 'line_follower/debug_image', 1)
        self.path_pub = self.create_publisher(Path, 'line_follower/path', 10)
        self.planned_path_pub = self.create_publisher(Path, 'line_follower/planned_path', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'line_follower/stations', 10)
        self.battery_pub = self.create_publisher(BatteryState, 'battery_state', 10)

        self.image_sub = self.create_subscription(
            CompressedImage, 'camera/image_raw/compressed', self._image_callback, image_qos
        )
        self.ir_sub = self.create_subscription(
            Image, 'ir/image_raw', self._ir_callback, image_qos
        )
        self.odom_sub = self.create_subscription(
            Odometry, str(self.get_parameter('odom_topic').value), self._odom_callback, 10
        )
        self.goal_str_sub = self.create_subscription(
            String, 'line_follower/goal', self._goal_str_callback, 10
        )
        rviz_goal_topic = str(self.get_parameter('rviz_goal_topic').value)
        if rviz_goal_topic == '/clicked_point':
            self.clicked_pt_sub = self.create_subscription(
                PointStamped, rviz_goal_topic, self._clicked_point_callback, 10
            )
        else:
            self.goal_pose_sub = self.create_subscription(
                PoseStamped, rviz_goal_topic, self._goal_pose_callback, 10
            )
        self.clear_path_srv = self.create_service(
            Trigger, 'line_follower/clear_path', self._clear_path_callback
        )
        self.marker_timer = self.create_timer(1.0, self._publish_station_markers)
        self.battery_timer = self.create_timer(1.0, self._battery_tick)
        self.add_on_set_parameters_callback(self._on_param_change)

        self.get_logger().info(
            'LineFollower (Dijkstra dual-lane) ready. Stations: '
            + ', '.join(FACTORY_STATIONS.keys())
        )

    def _on_param_change(self, params) -> SetParametersResult:
        for param in params:
            self.get_logger().info(f'Updated {param.name} = {param.value}')
        return SetParametersResult(successful=True)

    def _at_home_dock(self) -> bool:
        home = str(self.get_parameter('home_station').value)
        if home not in FACTORY_STATIONS:
            return False
        hx, hy = GRAPH_NODES[FACTORY_STATIONS[home]]
        tol = float(self.get_parameter('goal_tolerance').value) + 0.1
        return math.hypot(self.current_xy[0] - hx, self.current_xy[1] - hy) <= tol

    def _battery_tick(self) -> None:
        runtime = max(10.0, float(self.get_parameter('battery_runtime_sec').value))
        low_thresh = float(self.get_parameter('low_battery_threshold').value)
        charge_rate = float(self.get_parameter('charge_rate_per_sec').value)
        home = str(self.get_parameter('home_station').value)

        at_dock = self._at_home_dock()
        if at_dock and self.active_goal_name is None:
            self.battery_pct = min(100.0, self.battery_pct + charge_rate)
            status = (
                BatteryState.POWER_SUPPLY_STATUS_FULL
                if self.battery_pct >= 99.9
                else BatteryState.POWER_SUPPLY_STATUS_CHARGING
            )
            if self.battery_pct >= 99.9 and self.auto_charging:
                self.auto_charging = False
                self.get_logger().info(f'Battery full (100%) at {home}.')
        else:
            drain = (100.0 / runtime) if self.is_moving else 0.05
            self.battery_pct = max(0.0, self.battery_pct - drain)
            status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING

            if (not self.pendant.hold and self.battery_pct <= low_thresh
                    and self.active_goal_name != home and not at_dock):
                self.auto_charging = True
                self.get_logger().warn(
                    f'Low battery ({self.battery_pct:.1f}% <= {low_thresh:.0f}%), '
                    f'routing to {home}...'
                )
                self._set_named_goal(home)

        msg = BatteryState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.voltage = 12.0 * (0.85 + 0.15 * (self.battery_pct / 100.0))
        msg.percentage = self.battery_pct / 100.0
        msg.power_supply_status = status
        msg.present = True
        self.battery_pub.publish(msg)

    def _nearest_graph_node(self, x: float, y: float) -> str:
        return min(
            GRAPH_NODES.keys(),
            key=lambda k: math.hypot(x - GRAPH_NODES[k][0], y - GRAPH_NODES[k][1]),
        )

    def _set_named_goal(self, name: str) -> None:
        key = name.strip().lower()
        if key in ('stop', ''):
            self.pendant.revoke()
            self.active_goal_name = None
            self.route = []
            self.route_idx = 0
            self.stop_robot()
            self._publish_planned_path()
            self.get_logger().info('Goal cleared; robot stopped.')
        elif self.pendant.owner:
            return
        elif key == 'loop':
            self.pendant.hold = False
            self.active_goal_name = 'loop'
            self.route = []
            self.route_idx = 0
            self._publish_planned_path()
            self.get_logger().info('Goal set to continuous outer loop.')
        elif key in FACTORY_STATIONS:
            start_node = self._nearest_graph_node(*self.current_xy)
            goal_node = FACTORY_STATIONS[key]
            route = dijkstra_shortest_path(start_node, goal_node)
            if not route:
                self.get_logger().warn(f'No path found from {start_node} to {goal_node}')
                return
            self.pendant.hold = False
            self.active_goal_name = key
            self.route = route
            self.route_idx = 1 if len(route) > 1 else 0
            self._publish_planned_path()
            self.get_logger().info(f'Shortest path to {key}: {" -> ".join(route)}')
        else:
            self.get_logger().warn(
                f'Unknown station "{name}". Valid: {", ".join(FACTORY_STATIONS.keys())}, loop, stop'
            )
        self._publish_station_markers()

    def _set_point_goal(self, x: float, y: float) -> None:
        if self.pendant.owner:
            return
        nearest_station = min(
            FACTORY_STATIONS.keys(),
            key=lambda s: math.hypot(x - GRAPH_NODES[FACTORY_STATIONS[s]][0], y - GRAPH_NODES[FACTORY_STATIONS[s]][1]),
        )
        sx, sy = GRAPH_NODES[FACTORY_STATIONS[nearest_station]]
        if math.hypot(x - sx, y - sy) < 1.0:
            self._set_named_goal(nearest_station)
            return

        start_node = self._nearest_graph_node(*self.current_xy)
        goal_node = self._nearest_graph_node(x, y)
        route = dijkstra_shortest_path(start_node, goal_node)
        if not route:
            return
        self.pendant.hold = False
        self.active_goal_name = goal_node
        self.route = route
        self.route_idx = 1 if len(route) > 1 else 0
        self._publish_planned_path()
        self.get_logger().info(f'Shortest path to {goal_node}: {" -> ".join(route)}')
        self._publish_station_markers()

    def _goal_str_callback(self, msg: String) -> None:
        self._set_named_goal(msg.data)

    def _goal_pose_callback(self, msg: PoseStamped) -> None:
        self._set_point_goal(msg.pose.position.x, msg.pose.position.y)

    def _clicked_point_callback(self, msg: PointStamped) -> None:
        self._set_point_goal(msg.point.x, msg.point.y)

    def _clear_path_callback(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        self.path_msg.poses.clear()
        self.last_path_xy = None
        self.path_pub.publish(self.path_msg)
        res.success = True
        res.message = 'Cleared recorded path'
        return res

    def _publish_planned_path(self) -> None:
        p = Path()
        p.header.frame_id = 'map'
        p.header.stamp = self.get_clock().now().to_msg()
        for node_id in self.route:
            ps = PoseStamped()
            ps.header = p.header
            ps.pose.position.x, ps.pose.position.y = GRAPH_NODES[node_id]
            ps.pose.orientation.w = 1.0
            p.poses.append(ps)
        self.planned_path_pub.publish(p)

    def _odom_callback(self, msg: Odometry) -> None:
        self.pendant.observe_odom()
        ox = msg.pose.pose.position.x
        oy = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        oyaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        sx = float(self.get_parameter('start_x').value)
        sy = float(self.get_parameter('start_y').value)
        syaw = float(self.get_parameter('start_yaw').value)
        x = sx + ox * math.cos(syaw) - oy * math.sin(syaw)
        y = sy + ox * math.sin(syaw) + oy * math.cos(syaw)
        yaw = self._wrap_angle(syaw + oyaw)

        self.current_xy = (x, y)
        self.current_yaw = yaw

        if self.route and self.route_idx < len(self.route):
            tx, ty = GRAPH_NODES[self.route[self.route_idx]]
            tol = float(self.get_parameter('goal_tolerance').value)
            wp_rad = float(self.get_parameter('waypoint_radius').value)
            dist = math.hypot(x - tx, y - ty)

            if self.route_idx == len(self.route) - 1 and dist <= tol:
                self.get_logger().info(f'Reached destination: {self.active_goal_name}')
                self.active_goal_name = None
                self.route = []
                self.route_idx = 0
                self.stop_robot()
                self._publish_planned_path()
                self._publish_station_markers()
            elif self.route_idx < len(self.route) - 1 and dist <= wp_rad:
                self.route_idx += 1
                self.get_logger().info(f'Advancing to node {self.route[self.route_idx]}')

        min_dist = float(self.get_parameter('path_min_dist').value)
        if self.last_path_xy is not None:
            if math.hypot(x - self.last_path_xy[0], y - self.last_path_xy[1]) < min_dist:
                return

        pose = PoseStamped()
        pose.header.stamp = msg.header.stamp
        pose.header.frame_id = 'map'
        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.path_msg.header = pose.header
        self.path_msg.poses.append(pose)

        max_poses = int(self.get_parameter('max_path_poses').value)
        if max_poses > 0 and len(self.path_msg.poses) > max_poses:
            self.path_msg.poses = self.path_msg.poses[-max_poses:]

        self.last_path_xy = (x, y)
        self.path_pub.publish(self.path_msg)

    def _publish_station_markers(self) -> None:
        arr = MarkerArray()
        now = self.get_clock().now().to_msg()
        for idx, (name, node_id) in enumerate(FACTORY_STATIONS.items()):
            sx, sy = GRAPH_NODES[node_id]
            is_active = (self.active_goal_name == name)

            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = now
            m.ns = 'stations'
            m.id = idx
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = sx
            m.pose.position.y = sy
            m.pose.position.z = 0.02
            m.pose.orientation.w = 1.0
            m.scale.x = 0.45 if is_active else 0.30
            m.scale.y = 0.45 if is_active else 0.30
            m.scale.z = 0.04
            m.color.a = 0.9
            m.color.r, m.color.g, m.color.b = (0.1, 0.95, 0.2) if is_active else (0.95, 0.78, 0.08)
            arr.markers.append(m)

            lbl = Marker()
            lbl.header.frame_id = 'map'
            lbl.header.stamp = now
            lbl.ns = 'station_labels'
            lbl.id = 100 + idx
            lbl.type = Marker.TEXT_VIEW_FACING
            lbl.action = Marker.ADD
            lbl.pose.position.x = sx
            lbl.pose.position.y = sy
            lbl.pose.position.z = 0.45
            lbl.pose.orientation.w = 1.0
            lbl.scale.z = 0.25
            lbl.color.a = 1.0
            lbl.color.r, lbl.color.g, lbl.color.b = (0.2, 1.0, 0.3) if is_active else (1.0, 1.0, 1.0)
            lbl.text = name.upper().replace('_', ' ')
            arr.markers.append(lbl)

        self.marker_pub.publish(arr)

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

    @staticmethod
    def _wrap_angle(a: float) -> float:
        return math.atan2(math.sin(a), math.cos(a))

    def _ir_callback(self, msg: Image) -> None:
        if msg.width <= 0 or msg.height <= 0:
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8)
        channels = len(arr) // (msg.width * msg.height)
        if channels >= 3:
            img = arr.reshape(msg.height, msg.width, channels)[:, :, 0]
        else:
            img = arr.reshape(msg.height, msg.width)

        thresh = int(self.get_parameter('black_threshold').value)
        dark_mask = img < thresh
        cols = np.where(dark_mask.any(axis=0))[0]
        if len(cols) > 0:
            weights = dark_mask.sum(axis=0).astype(float)
            cx = float(np.sum(np.arange(msg.width) * weights) / np.sum(weights))
            self.ir_error = (cx - (msg.width - 1) / 2.0) / ((msg.width - 1) / 2.0)
        else:
            self.ir_error = None
        self.ir_stamp_sec = self.get_clock().now().nanoseconds * 1e-9

    def _image_callback(self, msg: CompressedImage) -> None:
        if self.pendant.owner:
            return
        frame = self._compressed_to_bgr(msg)
        if frame is None:
            return
        height, width = frame.shape[:2]

        roi_top = int(height * self.get_parameter('roi_top_ratio').value)
        roi_bottom = int(height * self.get_parameter('roi_bottom_ratio').value)
        roi_top = max(0, min(roi_top, height - 1))
        roi_bottom = max(roi_top + 1, min(roi_bottom, height))

        if self.active_goal_name is None:
            twist = Twist()
            self.is_moving = False
            self.cmd_pub.publish(twist)
            if self.get_parameter('publish_debug_image').value:
                st = 'CHARGING' if self._at_home_dock() and self.battery_pct < 99.9 else 'IDLE'
                self._publish_debug(frame, msg.header, roi_top, roi_bottom, None, None, f'{st} | BAT:{self.battery_pct:.0f}%')
            return

        # Check if we need an intersection / lane-switch turn toward the next planned node
        if self.route and self.route_idx < len(self.route):
            tx, ty = GRAPH_NODES[self.route[self.route_idx]]
            desired_yaw = math.atan2(ty - self.current_xy[1], tx - self.current_xy[0])
            yaw_err = self._wrap_angle(desired_yaw - self.current_yaw)
            if abs(yaw_err) > 0.35:
                twist = Twist()
                max_ang = float(self.get_parameter('max_angular_vel').value)
                twist.linear.x = 0.08 if abs(yaw_err) > 0.8 else 0.16
                twist.angular.z = max(-max_ang, min(max_ang, 2.0 * yaw_err))
                self.cmd_pub.publish(twist)
                if self.get_parameter('publish_debug_image').value:
                    self._publish_debug(
                        frame, msg.header, roi_top, roi_bottom, None, None,
                        f'TURN -> {self.route[self.route_idx]} ({math.degrees(yaw_err):.0f} deg)'
                    )
                return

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
        dt = (now_sec - self.last_time) if self.last_time is not None else 0.0
        self.last_time = now_sec

        twist = Twist()
        cx_global = None
        cy_global = None
        cam_error: float | None = None

        if valid_contours:
            # Prefer contour closest to image center to stay locked at T-junctions
            best_cx, best_cy, best_score = None, None, float('inf')
            for c in valid_contours:
                m = cv2.moments(c)
                if m['m00'] > 0:
                    cx = m['m10'] / m['m00']
                    cy = m['m01'] / m['m00']
                    score = abs(cx - width / 2.0)
                    if score < best_score:
                        best_score = score
                        best_cx, best_cy = cx, cy

            if best_cx is not None and best_cy is not None:
                cx_global = int(best_cx)
                cy_global = int(best_cy) + roi_top
                cam_error = (best_cx - (width / 2.0)) / (width / 2.0)

        ir_fresh = (self.ir_error is not None) and ((now_sec - self.ir_stamp_sec) < 0.25)
        ir_err = self.ir_error if ir_fresh else None

        # Fuse bottom IR bar (65%) and front camera lookahead (35%), with single-sensor fallback
        error: float | None = None
        if ir_err is not None and cam_error is not None:
            error = 0.65 * ir_err + 0.35 * cam_error
        elif ir_err is not None:
            error = ir_err
        elif cam_error is not None:
            error = cam_error

        if error is not None:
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

            angular_z = max(-max_ang, min(max_ang, -(kp * error + ki * self.integral + kd * derivative)))
            linear_x = max(min_lin, min(max_lin, max_lin * (1.0 - turn_gain * abs(error))))

            twist.linear.x = float(linear_x)
            twist.angular.z = float(angular_z)
            self.prev_error = error
            self.last_error = error
            self.lost_since = None
        else:
            if self.lost_since is None:
                self.lost_since = now_sec
            if (now_sec - self.lost_since) < float(self.get_parameter('lost_timeout_sec').value) and abs(self.last_error) > 1e-3:
                twist.angular.z = -math.copysign(float(self.get_parameter('search_angular_vel').value), self.last_error)

        self.is_moving = abs(twist.linear.x) > 0.01 or abs(twist.angular.z) > 0.01
        self.cmd_pub.publish(twist)

        if self.get_parameter('publish_debug_image').value:
            ir_tag = 'IR:ON' if ir_err is not None else 'IR:OFF'
            label = f'GO: {self.active_goal_name} {ir_tag} | BAT:{self.battery_pct:.0f}%'
            if error is None:
                label = f'LINE LOST ({self.active_goal_name}) | BAT:{self.battery_pct:.0f}%'
            self._publish_debug(frame, msg.header, roi_top, roi_bottom, cx_global, cy_global, label)

    def _publish_debug(
        self, frame: np.ndarray, header: Header, roi_top: int, roi_bottom: int,
        cx: int | None, cy: int | None, status: str,
    ) -> None:
        debug = frame.copy()
        width = debug.shape[1]
        cv2.rectangle(debug, (0, roi_top), (width - 1, roi_bottom), (255, 200, 0), 2)
        cv2.line(debug, (width // 2, roi_top), (width // 2, roi_bottom), (200, 200, 200), 1)
        if cx is not None and cy is not None:
            cv2.circle(debug, (cx, cy), 8, (0, 255, 0), -1)
            color = (0, 255, 0)
        else:
            color = (0, 200, 255)
        cv2.putText(debug, status, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)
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
