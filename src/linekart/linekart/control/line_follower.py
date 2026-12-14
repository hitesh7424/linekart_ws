import json
import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rcl_interfaces.msg import SetParametersResult
from ros_gz_interfaces.srv import SetEntityPose
from sensor_msgs.msg import BatteryState, CompressedImage, Image, LaserScan
from std_msgs.msg import Empty, Float64, Header, String
from std_srvs.srv import Trigger
from visualization_msgs.msg import Marker, MarkerArray

from linekart.control.factory import (
    FACTORY_STATIONS, GRAPH_NODES, dijkstra_shortest_path, path_length_meters,
)
from linekart.control.pendant import Pendant


MATERIAL_JOBS: list[tuple[str, str]] = [
    ('raw_material', 'assembly'),
    ('assembly', 'quality_check'),
    ('quality_check', 'packaging'),
    ('packaging', 'finished_goods'),
    ('finished_goods', 'loading_dock'),
]

STATION_PAD_XY: dict[str, tuple[float, float]] = {
    'raw_material': (-4.0, 0.55),
    'assembly': (0.0, 0.55),
    'quality_check': (4.0, 0.55),
    'packaging': (7.15, -2.2),
    'finished_goods': (2.0, -4.95),
    'loading_dock': (-5.95, -2.2),
}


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
        self.declare_parameter('manual_max_linear_vel', 0.35)
        self.declare_parameter('manual_max_angular_vel', 1.5)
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
        self.declare_parameter('battery_runtime_sec', 600.0)
        self.declare_parameter('low_battery_threshold', 15.0)
        self.declare_parameter('return_reserve_sec', 15.0)
        self.declare_parameter('return_safety_factor', 1.8)
        self.declare_parameter('charge_rate_per_sec', 15.0)
        self.declare_parameter('auto_dispatch', True)
        self.declare_parameter('task_dwell_sec', 2.0)
        self.declare_parameter('stop_distance', 0.45)
        self.declare_parameter('slow_distance', 0.75)
        self.declare_parameter('task_stations', ['raw_material', 'assembly', 'quality_check'])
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
        self.last_status: str = 'IDLE'
        self.task_idx: int = 0
        self.idle_since_sec: float | None = None
        self.auto_paused: bool = False
        self.min_front_dist: float = float('inf')
        self.scan_stamp_sec: float = 0.0
        self.sim_stop_fault = ''
        self.sim_line_lost: bool = False
        self.battery_before_fault: float | None = None
        self.robot_ns: str = self.get_namespace().strip('/') or 'lk01'
        self.blocked_since_sec: float | None = None
        self.yield_until_sec: float = 0.0
        self.yield_hold_until_sec: float = 0.0
        self.fleet_peers: dict[str, dict] = {}
        bot_num = int(self.robot_ns[-2:]) if self.robot_ns[-2:].isdigit() else 1
        self.crate_name: str = f'cargo_crate_{bot_num}'
        self.fork_height: float = 0.03
        self.carrying_cargo: bool = False
        self.current_job: tuple[str, str] | None = None
        self.job_phase: str = 'IDLE'
        self.fork_op_start_sec: float | None = None
        self.fork_staged: bool = False
        self.cargo_pad_xy: tuple[float, float] = STATION_PAD_XY['raw_material']
        self._pose_req_inflight: bool = False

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
        self.v2v_pub = self.create_publisher(String, '/fleet/v2v_status', 10)
        self.fork_pub = self.create_publisher(Float64, 'fork_cmd', 10)
        self.fork_attach_pub = self.create_publisher(Empty, 'fork_attach', 10)
        self.fork_detach_pub = self.create_publisher(Empty, 'fork_detach', 10)
        self.cargo_pub = self.create_publisher(String, 'cargo_state', 10)
        self.cargo_marker_pub = self.create_publisher(Marker, 'cargo_marker', 10)
        self.set_pose_client = self.create_client(SetEntityPose, '/world/factory_dual_lane/set_pose')

        self.image_sub = self.create_subscription(
            CompressedImage, 'camera/image/compressed', self._image_callback, image_qos
        )
        self.ir_sub = self.create_subscription(
            Image, 'ir/image_raw', self._ir_callback, image_qos
        )
        self.scan_sub = self.create_subscription(
            LaserScan, 'scan', self._scan_callback, image_qos
        )
        self.odom_sub = self.create_subscription(
            Odometry, str(self.get_parameter('odom_topic').value), self._odom_callback, 10
        )
        self.goal_str_sub = self.create_subscription(
            String, 'line_follower/goal', self._goal_str_callback, 10
        )
        self.failsafe_sub = self.create_subscription(
            String, 'safety_failsafe', self._failsafe_callback, 10
        )
        self.global_failsafe_sub = self.create_subscription(
            String, '/safety_failsafe', self._failsafe_callback, 10
        )
        self.v2v_sub = self.create_subscription(
            String, '/fleet/v2v_status', self._v2v_callback, 10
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
        self.v2v_timer = self.create_timer(0.2, self._publish_v2v)
        self.fork_timer = self.create_timer(0.1, self._fork_tick)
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
        tol = max(0.35, float(self.get_parameter('goal_tolerance').value) + 0.20)
        return math.hypot(self.current_xy[0] - hx, self.current_xy[1] - hy) <= tol

    def _estimated_return_time_sec(self, home: str) -> float:
        if home not in FACTORY_STATIONS:
            return 0.0
        cur_node = self._nearest_graph_node(*self.current_xy)
        route = dijkstra_shortest_path(cur_node, FACTORY_STATIONS[home])
        dist = path_length_meters(route) if route else math.hypot(
            self.current_xy[0] - GRAPH_NODES[FACTORY_STATIONS[home]][0],
            self.current_xy[1] - GRAPH_NODES[FACTORY_STATIONS[home]][1],
        )
        speed = max(0.10, float(self.get_parameter('max_linear_vel').value) * 0.8)
        reserve = float(self.get_parameter('return_reserve_sec').value)
        factor = float(self.get_parameter('return_safety_factor').value)
        return factor * (dist / speed) + reserve

    def _battery_tick(self) -> None:
        runtime = max(10.0, float(self.get_parameter('battery_runtime_sec').value))
        low_thresh = float(self.get_parameter('low_battery_threshold').value)
        charge_rate = float(self.get_parameter('charge_rate_per_sec').value)
        home = str(self.get_parameter('home_station').value)
        now_sec = self.get_clock().now().nanoseconds * 1e-9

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
                self.idle_since_sec = now_sec
                self.get_logger().info(f'Battery full (100%) at {home}; resuming factory tasks.')
        else:
            drain = (100.0 / runtime) if self.is_moving else 0.02
            self.battery_pct = max(0.0, self.battery_pct - drain)
            status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING

            remaining_sec = (self.battery_pct / 100.0) * runtime
            needed_return_sec = self._estimated_return_time_sec(home)

            if (not self.pendant.hold
                    and (remaining_sec <= needed_return_sec or self.battery_pct <= low_thresh)
                    and self.active_goal_name != home and not at_dock):
                self.auto_charging = True
                self.get_logger().warning(
                    f'Battery low ({self.battery_pct:.1f}%, ~{remaining_sec:.0f}s left <= '
                    f'{needed_return_sec:.0f}s needed to return), routing to {home}...'
                )
                self._set_named_goal(home)

        # Autonomous factory material-handling job dispatch when idle & sufficiently charged
        if (bool(self.get_parameter('auto_dispatch').value)
                and not self.auto_paused
                and not self.auto_charging
                and not self.pendant.hold
                and self.active_goal_name is None
                and self.job_phase == 'IDLE'
                and (not at_dock or self.battery_pct >= 99.9)):
            if MATERIAL_JOBS:
                if self.idle_since_sec is None:
                    self.idle_since_sec = now_sec
                dwell = float(self.get_parameter('task_dwell_sec').value)
                if (now_sec - self.idle_since_sec) >= dwell:
                    pick_st, place_st = MATERIAL_JOBS[self.task_idx % len(MATERIAL_JOBS)]
                    self.task_idx = (self.task_idx + 1) % len(MATERIAL_JOBS)
                    self.idle_since_sec = None
                    self.current_job = (pick_st, place_st)
                    self.job_phase = 'TO_PICK'
                    self.get_logger().info(f'Auto-dispatching material job: {pick_st} -> {place_st}')
                    self._set_named_goal(pick_st)
        else:
            self.idle_since_sec = None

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
        returning = key == 'return_home'
        if returning:
            key = str(self.get_parameter('home_station').value)
            if key not in FACTORY_STATIONS:
                return
        if key in ('stop', ''):
            self.pendant.revoke()
            self.yield_until_sec = self.yield_hold_until_sec = 0.0
            self.blocked_since_sec = None
            self.active_goal_name = None
            self.route = []
            self.route_idx = 0
            self.job_phase = 'IDLE'
            self.current_job = None
            self.fork_op_start_sec = None
            self.fork_staged = False
            self.stop_robot()
            self._publish_planned_path()
            self.get_logger().info('Goal cleared; robot stopped.')
        elif self.pendant.owner or self.sim_stop_fault:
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
                self.get_logger().warning(f'No path found from {start_node} to {goal_node}')
                return
            self.auto_paused = returning
            self.pendant.hold = False
            self.active_goal_name = key
            if self.current_job and key not in self.current_job:
                self.job_phase = 'IDLE'
                self.current_job = None
                self.fork_op_start_sec = None
                self.fork_staged = False
            self.route = route
            self.route_idx = 1 if len(route) > 1 else 0
            self._publish_planned_path()
            self.get_logger().info(f'Shortest path to {key}: {" -> ".join(route)}')
        else:
            self.get_logger().warning(
                f'Unknown station "{name}". Valid: {", ".join(FACTORY_STATIONS.keys())}, loop, stop'
            )
        self._publish_station_markers()

    def _set_point_goal(self, x: float, y: float) -> None:
        if self.pendant.owner or self.sim_stop_fault:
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
        self.auto_paused = False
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
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))

        self.current_xy = (x, y)
        self.current_yaw = yaw

        if self.route and self.route_idx < len(self.route):
            tx, ty = GRAPH_NODES[self.route[self.route_idx]]
            tol = float(self.get_parameter('goal_tolerance').value)
            wp_rad = float(self.get_parameter('waypoint_radius').value)
            dist = math.hypot(x - tx, y - ty)

            if self.route_idx == len(self.route) - 1 and dist <= tol:
                arrived_station = self.active_goal_name
                self.get_logger().info(f'Reached destination: {arrived_station}')
                self.active_goal_name = None
                self.route = []
                self.route_idx = 0
                self.stop_robot()
                self._publish_planned_path()
                self._publish_station_markers()
                now_sec = self.get_clock().now().nanoseconds * 1e-9
                if self.job_phase == 'TO_PICK' and self.current_job and arrived_station == self.current_job[0]:
                    self.job_phase = 'PICKING'
                    self.fork_op_start_sec = now_sec
                elif self.job_phase == 'TO_PLACE' and self.current_job and arrived_station == self.current_job[1]:
                    self.job_phase = 'PLACING'
                    self.fork_op_start_sec = now_sec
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
            self.get_logger().warning('Failed to decode CompressedImage', throttle_duration_sec=5.0)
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

    def _failsafe_callback(self, msg: String) -> None:
        cmd = msg.data.strip().lower()
        if cmd in ('battery_low', 'battery_down', 'battery_zero', 'battery_dead'):
            if self.battery_before_fault is None:
                self.battery_before_fault = self.battery_pct
        if cmd in ('battery_low', 'battery_down'):
            low_thresh = float(self.get_parameter('low_battery_threshold').value)
            self.battery_pct = min(self.battery_pct, max(1.0, low_thresh - 1.0))
            self.get_logger().warning(f'[FAILSAFE] Simulated low battery ({self.battery_pct:.1f}%)')
        elif cmd in ('battery_zero', 'battery_dead', 'collision', 'obstacle', 'estop'):
            if cmd in ('battery_zero', 'battery_dead'):
                self.battery_pct = 0.0
            self.sim_stop_fault = cmd
            self.pendant.hold = True
            self._set_named_goal('stop')
            self.get_logger().error(f'[FAILSAFE] Simulated {cmd} - robot halted')
        elif cmd == 'line_lost':
            self.sim_line_lost = True
            self.get_logger().warning('[FAILSAFE] Simulated line loss')
        elif cmd in ('clear', 'reset', 'ok'):
            if self.sim_stop_fault:
                # Invalidate any arm request sent before the fault was cleared.
                self.pendant.revoke()
            self.sim_stop_fault = ''
            self.sim_line_lost = False
            if self.battery_before_fault is not None:
                self.battery_pct = max(self.battery_pct, self.battery_before_fault)
                self.battery_before_fault = None
            self.get_logger().info('[FAILSAFE] Cleared all simulated failsafes')
        else:
            self.get_logger().warning(
                f'Unknown failsafe "{msg.data}". Valid: battery_down, battery_dead, collision, estop, line_lost, clear'
            )

    def _v2v_callback(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        ns = data.get('ns')
        if ns and ns != self.robot_ns:
            data['stamp'] = self.get_clock().now().nanoseconds * 1e-9
            self.fleet_peers[ns] = data

    def _publish_v2v(self) -> None:
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        payload = {
            'ns': self.robot_ns,
            'x': round(self.current_xy[0], 3),
            'y': round(self.current_xy[1], 3),
            'blocked': self.blocked_since_sec is not None,
            'yielding': now_sec < self.yield_hold_until_sec,
            'charging_priority': self.auto_charging,
        }
        self.v2v_pub.publish(String(data=json.dumps(payload)))

    def _should_yield_to_peer(self, now_sec: float) -> str | None:
        """Return peer namespace to yield to if a higher-priority peer is nearby."""
        for ns, peer in self.fleet_peers.items():
            if (now_sec - peer.get('stamp', 0.0)) > 1.5:
                continue
            if peer.get('yielding'):
                continue
            dist = math.hypot(self.current_xy[0] - peer['x'], self.current_xy[1] - peer['y'])
            if dist <= 1.0:
                # Higher priority: charging_priority=True, or smaller namespace (lk01 > lk02 > lk03 > lk04)
                peer_prio = (1 if peer.get('charging_priority') else 0, -int(ns[-2:]) if ns[-2:].isdigit() else 0)
                my_prio = (1 if self.auto_charging else 0, -int(self.robot_ns[-2:]) if self.robot_ns[-2:].isdigit() else 0)
                if peer_prio > my_prio:
                    return ns
        return None

    def _scan_callback(self, msg: LaserScan) -> None:
        valid = [r for r in msg.ranges if msg.range_min <= r <= msg.range_max and math.isfinite(r)]
        self.min_front_dist = min(valid) if valid else float('inf')
        self.scan_stamp_sec = self.get_clock().now().nanoseconds * 1e-9

    def _ir_callback(self, msg: Image) -> None:
        if self.pendant.owner or msg.width <= 0 or msg.height <= 0:
            return

        now_sec = self.get_clock().now().nanoseconds * 1e-9
        stop_dist = float(self.get_parameter('stop_distance').value)
        slow_dist = float(self.get_parameter('slow_distance').value)
        scan_fresh = (now_sec - self.scan_stamp_sec) < 0.5
        front_dist = self.min_front_dist if scan_fresh else float('inf')

        if self.sim_stop_fault or self.pendant.hold or self.battery_pct <= 0.0:
            self.is_moving = False
            self.cmd_pub.publish(Twist())
            if self.battery_pct <= 0.0:
                reason = 'BATTERY 0% STOP'
            elif self.sim_stop_fault:
                reason = 'FAILSAFE STOP'
            else:
                reason = 'HOLD'
            self.last_status = f'{reason} | BAT:{self.battery_pct:.0f}%'
            return

        if self.job_phase in ('PICKING', 'PLACING'):
            self.is_moving = False
            self.cmd_pub.publish(Twist())
            self.last_status = f'FORK {self.job_phase} | BAT:{self.battery_pct:.0f}%'
            return

        if now_sec < self.yield_until_sec:
            twist = Twist()
            twist.linear.x = -0.25
            self.is_moving = True
            self.cmd_pub.publish(twist)
            self.last_status = f'V2V YIELD BACKUP | BAT:{self.battery_pct:.0f}%'
            return

        if now_sec < self.yield_hold_until_sec:
            self.is_moving = False
            self.cmd_pub.publish(Twist())
            self.last_status = f'V2V YIELD WAIT | BAT:{self.battery_pct:.0f}%'
            return

        if front_dist <= stop_dist:
            if self.blocked_since_sec is None:
                self.blocked_since_sec = now_sec
            elif (now_sec - self.blocked_since_sec) >= 1.5:
                peer_ns = self._should_yield_to_peer(now_sec)
                if peer_ns is not None:
                    self.yield_until_sec = now_sec + 1.5
                    self.yield_hold_until_sec = now_sec + 3.5
                    self.blocked_since_sec = None
                    self.get_logger().info(f'[V2V] Yielding to {peer_ns}: backing up to give way')
                    return
            self.is_moving = False
            self.cmd_pub.publish(Twist())
            self.last_status = f'OBSTACLE {front_dist:.2f}m | BAT:{self.battery_pct:.0f}%'
            return
        self.blocked_since_sec = None

        if self.active_goal_name is None:
            self.is_moving = False
            self.cmd_pub.publish(Twist())
            st = 'CHARGING' if self._at_home_dock() and self.battery_pct < 99.9 else 'IDLE'
            self.last_status = f'{st} | BAT:{self.battery_pct:.0f}%'
            return

        # Intersection / lane-switch turn toward next planned graph node
        if self.route and self.route_idx < len(self.route):
            tx, ty = GRAPH_NODES[self.route[self.route_idx]]
            desired_yaw = math.atan2(ty - self.current_xy[1], tx - self.current_xy[0])
            yaw_err = self._wrap_angle(desired_yaw - self.current_yaw)
            if abs(yaw_err) > 0.25:
                twist = Twist()
                max_ang = float(self.get_parameter('max_angular_vel').value)
                twist.linear.x = 0.02 if abs(yaw_err) > 0.5 else 0.12
                twist.angular.z = max(-max_ang, min(max_ang, 2.0 * yaw_err))
                self.is_moving = True
                self.cmd_pub.publish(twist)
                self.last_status = f'TURN -> {self.route[self.route_idx]} ({math.degrees(yaw_err):.0f} deg)'
                return

        arr = np.frombuffer(msg.data, dtype=np.uint8)
        channels = len(arr) // (msg.width * msg.height)
        img = arr.reshape(msg.height, msg.width, channels)[:, :, 0] if channels >= 3 else arr.reshape(msg.height, msg.width)

        thresh = int(self.get_parameter('black_threshold').value)
        dark_mask = img < thresh
        col_hits = dark_mask.sum(axis=0).astype(float)
        cols = np.where(col_hits > 0)[0]

        error: float | None = None
        if len(cols) > 0 and not self.sim_line_lost:
            # Split into contiguous column runs and pick the run closest to center (handles T-junctions)
            runs = np.split(cols, np.where(np.diff(cols) > 1)[0] + 1)
            mid = (msg.width - 1) / 2.0
            best_cx = None
            best_dist = float('inf')
            for run in runs:
                w = col_hits[run]
                cx = float(np.sum(run * w) / np.sum(w))
                if abs(cx - mid) < best_dist:
                    best_dist = abs(cx - mid)
                    best_cx = cx
            if best_cx is not None:
                error = (best_cx - mid) / mid

        self.ir_error = error
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        dt = (now_sec - self.last_time) if self.last_time is not None else 0.0
        self.last_time = now_sec

        twist = Twist()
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
            if front_dist < slow_dist and slow_dist > stop_dist:
                scale = max(0.25, (front_dist - stop_dist) / (slow_dist - stop_dist))
                linear_x *= scale

            twist.linear.x = float(linear_x)
            twist.angular.z = float(angular_z)
            self.prev_error = error
            self.last_error = error
            self.lost_since = None
            self.last_status = f'IR -> {self.active_goal_name} v={linear_x:.2f} | BAT:{self.battery_pct:.0f}%'
        else:
            # If IR loses the line while on a planned route, guide toward the next graph node to re-acquire
            if self.route and self.route_idx < len(self.route):
                tx, ty = GRAPH_NODES[self.route[self.route_idx]]
                desired_yaw = math.atan2(ty - self.current_xy[1], tx - self.current_xy[0])
                yaw_err = self._wrap_angle(desired_yaw - self.current_yaw)
                max_ang = float(self.get_parameter('max_angular_vel').value)
                twist.linear.x = 0.10 if abs(yaw_err) < 0.5 else 0.02
                twist.angular.z = max(-max_ang, min(max_ang, 2.0 * yaw_err))
                self.last_status = f'RECOVER -> {self.route[self.route_idx]} | BAT:{self.battery_pct:.0f}%'
            else:
                if self.lost_since is None:
                    self.lost_since = now_sec
                if (now_sec - self.lost_since) < float(self.get_parameter('lost_timeout_sec').value) and abs(self.last_error) > 1e-3:
                    twist.angular.z = -math.copysign(float(self.get_parameter('search_angular_vel').value), self.last_error)
                self.last_status = f'IR LOST ({self.active_goal_name}) | BAT:{self.battery_pct:.0f}%'

        self.is_moving = abs(twist.linear.x) > 0.01 or abs(twist.angular.z) > 0.01
        self.cmd_pub.publish(twist)

    def _image_callback(self, msg: CompressedImage) -> None:
        if not self.get_parameter('publish_debug_image').value:
            return
        frame = self._compressed_to_bgr(msg)
        if frame is None:
            return
        height = frame.shape[0]
        roi_top = max(0, min(int(height * self.get_parameter('roi_top_ratio').value), height - 1))
        roi_bottom = max(roi_top + 1, min(int(height * self.get_parameter('roi_bottom_ratio').value), height))
        self._publish_debug(frame, msg.header, roi_top, roi_bottom, None, None, self.last_status)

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

    def _send_crate_pose(self, x: float, y: float, z: float, yaw: float) -> None:
        if self._pose_req_inflight or not self.set_pose_client.service_is_ready():
            return
        req = SetEntityPose.Request()
        req.entity.name = self.crate_name
        req.pose.position.x = float(x)
        req.pose.position.y = float(y)
        req.pose.position.z = float(z)
        req.pose.orientation.z = math.sin(yaw / 2.0)
        req.pose.orientation.w = math.cos(yaw / 2.0)
        self._pose_req_inflight = True
        fut = self.set_pose_client.call_async(req)
        fut.add_done_callback(lambda _f: setattr(self, '_pose_req_inflight', False))

    def _publish_cargo_marker(self, x: float, y: float, z: float, yaw: float) -> None:
        m = Marker()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = f'{self.robot_ns}_cargo'
        m.id = 0
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position.x = float(x)
        m.pose.position.y = float(y)
        m.pose.position.z = float(z)
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        m.scale.x = 0.11
        m.scale.y = 0.11
        m.scale.z = 0.09
        m.color.r = 0.88 if self.carrying_cargo else 0.55
        m.color.g = 0.58 if self.carrying_cargo else 0.42
        m.color.b = 0.18
        m.color.a = 0.95
        self.cargo_marker_pub.publish(m)

    def _fork_tick(self) -> None:
        now_sec = self.get_clock().now().nanoseconds * 1e-9

        if self.job_phase == 'PICKING' and self.fork_op_start_sec is not None:
            dt = now_sec - self.fork_op_start_sec
            if dt < 0.75:
                self.fork_height = 0.0
                if dt >= 0.35 and not self.fork_staged:
                    self.fork_staged = True
                    cx = self.current_xy[0] + 0.23 * math.cos(self.current_yaw)
                    cy = self.current_xy[1] + 0.23 * math.sin(self.current_yaw)
                    self._send_crate_pose(cx, cy, 0.095, self.current_yaw)
            elif dt < 1.8:
                if not self.carrying_cargo and self.current_job:
                    self.fork_attach_pub.publish(Empty())
                    self.carrying_cargo = True
                    self.get_logger().info(
                        f'Forklift PICKED material at {self.current_job[0]} -> delivering to {self.current_job[1]}'
                    )
                self.fork_height = 0.11
            else:
                if self.current_job:
                    self.job_phase = 'TO_PLACE'
                    self.fork_op_start_sec = None
                    self.fork_staged = False
                    self._set_named_goal(self.current_job[1])

        elif self.job_phase == 'PLACING' and self.fork_op_start_sec is not None:
            dt = now_sec - self.fork_op_start_sec
            if dt < 0.7:
                self.fork_height = 0.0
            elif dt < 1.5:
                if self.carrying_cargo and self.current_job:
                    self.fork_detach_pub.publish(Empty())
                    self.carrying_cargo = False
                    self.get_logger().info(f'Forklift UNLOADED material at {self.current_job[1]}')
                self.fork_height = 0.03
            else:
                if self.current_job:
                    self.cargo_pad_xy = STATION_PAD_XY.get(self.current_job[1], self.current_xy)
                    self._send_crate_pose(self.cargo_pad_xy[0], self.cargo_pad_xy[1], 0.075, 0.0)
                self.job_phase = 'IDLE'
                self.current_job = None
                self.fork_op_start_sec = None
                self.fork_staged = False
                self.idle_since_sec = now_sec

        self.fork_pub.publish(Float64(data=float(self.fork_height)))

        if self.carrying_cargo:
            cx = self.current_xy[0] + 0.23 * math.cos(self.current_yaw)
            cy = self.current_xy[1] + 0.23 * math.sin(self.current_yaw)
            cz = 0.085 + self.fork_height
            self._publish_cargo_marker(cx, cy, cz, self.current_yaw)
        else:
            self._publish_cargo_marker(self.cargo_pad_xy[0], self.cargo_pad_xy[1], 0.055, 0.0)

        payload = {
            'robot': self.robot_ns,
            'crate': self.crate_name,
            'carrying': self.carrying_cargo,
            'job_phase': self.job_phase,
            'fork_height': round(self.fork_height, 3),
            'from': self.current_job[0] if self.current_job else None,
            'to': self.current_job[1] if self.current_job else None,
        }
        self.cargo_pub.publish(String(data=json.dumps(payload)))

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
