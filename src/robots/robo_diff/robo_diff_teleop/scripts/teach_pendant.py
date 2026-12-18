#!/usr/bin/env python3
"""Teach-pendant GUI controller for robo_bot (single or multi-robot namespace)."""

import json
import math
import threading
import time
import tkinter as tk
from collections import deque
from tkinter import ttk

from nav2_msgs.action import DockRobot, UndockRobot
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState, LaserScan
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import SetBool, Trigger


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(a):
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class TeachPendantNode(Node):
    def __init__(self, initial_ns=''):
        super().__init__('robo_teach_pendant')
        self.declare_parameter('robot_namespace', initial_ns)
        ns = self.get_parameter('robot_namespace').get_parameter_value().string_value
        self.lock = threading.Lock()
        self.pose = (0.0, 0.0, 0.0)
        self.vel = (0.0, 0.0)
        self.lidar_min = None
        self.ir_luma = None
        self.top_plate_pos = 0.0
        self.control_mode = 'UNKNOWN'
        self.dock_status = {'state': 'IDLE', 'progress': 0.0, 'marker_detected': False, 'failure_reason': '', 'stations': ['dock_0']}
        self._last_dock_state = None
        self._last_dock_err = ''
        self._last_marker = None
        self._last_faults = ()
        self._last_estop = None
        self._logs = deque(maxlen=400)

        self.cmd_pub = None
        self.lift_pub = None
        self.estop_pub = None
        self.mode_req_pub = None
        self.fault_reset_cli = None
        self.safe_move_cli = None
        self.dock_cli = None
        self.undock_cli = None
        self._dock_goal_handle = None
        self._undock_goal_handle = None
        self.subs = []
        self.namespace = ''
        self.set_namespace(ns)

    def add_log(self, source: str, message: str):
        ts = time.strftime('%H:%M:%S')
        line = f'[{ts}] [{source}] {message}'
        with self.lock:
            self._logs.append(line)

    def pop_logs(self):
        with self.lock:
            if not self._logs:
                return []
            items = list(self._logs)
            self._logs.clear()
            return items

    def _prefix(self, ns):
        clean = ns.strip().strip('/')
        return f'/{clean}' if clean else ''

    def set_namespace(self, ns):
        clean = ns.strip().strip('/')
        prefix = self._prefix(clean)
        with self.lock:
            for sub in self.subs:
                self.destroy_subscription(sub)
            self.subs.clear()
            if self.cmd_pub is not None:
                self.destroy_publisher(self.cmd_pub)
            if self.lift_pub is not None:
                self.destroy_publisher(self.lift_pub)
            if self.estop_pub is not None:
                self.destroy_publisher(self.estop_pub)
            if self.mode_req_pub is not None:
                self.destroy_publisher(self.mode_req_pub)
            if self.fault_reset_cli is not None:
                self.destroy_client(self.fault_reset_cli)
            if self.safe_move_cli is not None:
                self.destroy_client(self.safe_move_cli)
            if self.dock_cli is not None:
                self.dock_cli.destroy()
            if self.undock_cli is not None:
                self.undock_cli.destroy()

            self.namespace = clean
            self.cmd_pub = self.create_publisher(Twist, f'{prefix}/teleop/cmd_vel', 10)
            self.lift_pub = self.create_publisher(Float64, f'{prefix}/lift/command', 10)
            self.estop_pub = self.create_publisher(Bool, f'{prefix}/control/estop', 10)
            self.mode_req_pub = self.create_publisher(String, f'{prefix}/control/mode_request', 10)
            self.fault_reset_cli = self.create_client(Trigger, f'{prefix}/control/fault_reset')
            self.safe_move_cli = self.create_client(SetBool, f'{prefix}/control/manual_obstacle_stop')
            self.dock_cli = ActionClient(self, DockRobot, f'{prefix}/dock_robot')
            self.undock_cli = ActionClient(self, UndockRobot, f'{prefix}/undock_robot')

            self.subs.append(self.create_subscription(Odometry, f'{prefix}/odom', self._on_odom, 10))
            self.subs.append(self.create_subscription(LaserScan, f'{prefix}/scan', self._on_scan, 10))
            self.subs.append(self.create_subscription(Image, f'{prefix}/ir_sensor/image_raw', self._on_ir, 10))
            self.subs.append(self.create_subscription(JointState, f'{prefix}/joint_states', self._on_joints, 10))
            self.subs.append(self.create_subscription(String, f'{prefix}/control/mode', self._on_mode, 10))
            self.subs.append(self.create_subscription(String, f'{prefix}/control/status', self._on_control_status, 10))
            self.subs.append(self.create_subscription(String, f'{prefix}/docking/status', self._on_dock_status, 10))
        self.add_log('SYS', f'Connected namespace: /{clean or "(default)"}')

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        with self.lock:
            self.pose = (p.x, p.y, yaw)
            self.vel = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def _on_scan(self, msg):
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        with self.lock:
            self.lidar_min = min(valid) if valid else None

    def _on_ir(self, msg):
        if msg.data:
            avg = sum(msg.data) / len(msg.data)
            with self.lock:
                self.ir_luma = avg

    def _on_joints(self, msg):
        if 'top_plate_joint' in msg.name:
            idx = msg.name.index('top_plate_joint')
            if idx < len(msg.position):
                with self.lock:
                    self.top_plate_pos = msg.position[idx]

    def _on_mode(self, msg):
        prev = None
        with self.lock:
            prev = self.control_mode
            self.control_mode = msg.data
        if prev != msg.data:
            self.add_log('CTRL', f'Mode: {prev} -> {msg.data}')

    def _on_control_status(self, msg):
        try:
            data = json.loads(msg.data)
        except Exception:
            return
        faults = tuple(data.get('faults') or ())
        estop = bool(data.get('estop_active', False))
        prev_faults = self._last_faults
        prev_estop = self._last_estop
        self._last_faults = faults
        self._last_estop = estop
        if prev_estop is not None and estop != prev_estop:
            self.add_log('CTRL', 'E-STOP latched' if estop else 'E-STOP cleared')
        if faults != prev_faults:
            if faults:
                self.add_log('CTRL', f'Faults active: {", ".join(faults)}')
            elif prev_faults:
                self.add_log('CTRL', 'All control faults cleared')

    def _on_dock_status(self, msg):
        try:
            data = json.loads(msg.data)
            with self.lock:
                self.dock_status = data
            state = str(data.get('state', 'IDLE'))
            err = str(data.get('failure_reason') or '')
            mk = bool(data.get('marker_detected', False))
            if state != self._last_dock_state:
                owner = data.get('owner', '')
                prog = int(round(float(data.get('progress', 0.0)) * 100))
                self.add_log('DOCK', f'State -> {state} ({prog}%, owner={owner})')
                self._last_dock_state = state
            if err and err != self._last_dock_err:
                self.add_log('DOCK', f'Error: {err}')
            self._last_dock_err = err
            if self._last_marker is not None and mk != self._last_marker:
                self.add_log('PERC', 'ArUco marker acquired' if mk else 'ArUco marker lost')
            self._last_marker = mk
        except Exception:
            pass

    def request_mode(self, mode_str: str):
        self.add_log('UI', f'Request mode -> {mode_str}')
        with self.lock:
            if self.mode_req_pub is not None:
                self.mode_req_pub.publish(String(data=mode_str))

    def reset_fault(self):
        self.add_log('UI', 'Requested fault reset')
        with self.lock:
            cli = self.fault_reset_cli
        if cli is not None and cli.service_is_ready():
            cli.call_async(Trigger.Request())
        else:
            self.add_log('CTRL', 'fault_reset service unavailable')

    def set_safe_movement(self, enabled: bool):
        self.add_log('UI', f'Safe movement (LiDAR stop): {"ON" if enabled else "OFF"}')
        with self.lock:
            cli = self.safe_move_cli
        if cli is not None and cli.service_is_ready():
            req = SetBool.Request()
            req.data = bool(enabled)
            cli.call_async(req)

    def send_dock(self, station_id: str = 'dock_0'):
        sid = station_id.strip() or 'dock_0'
        with self.lock:
            cli = self.dock_cli
        if cli is None or not cli.server_is_ready():
            self.add_log('DOCK', 'dock_robot action server not ready')
            return
        self.add_log('DOCK', f'Sending Dock goal (station={sid})')
        goal = DockRobot.Goal()
        goal.use_dock_id = True
        goal.dock_id = sid
        goal.navigate_to_staging_pose = True
        goal.max_staging_time = 60.0
        fut = cli.send_goal_async(goal, feedback_callback=self._on_dock_feedback)
        fut.add_done_callback(self._on_dock_goal_resp)

    def _on_dock_feedback(self, fb_msg):
        fb = fb_msg.feedback
        self.add_log('DOCK', f'Feedback: state={fb.state}, elapsed={fb.docking_time.sec}s')

    def _on_dock_goal_resp(self, future):
        try:
            gh = future.result()
        except Exception as exc:
            self.add_log('DOCK', f'Dock goal failed: {exc}')
            return
        self._dock_goal_handle = gh
        if not gh or not gh.accepted:
            self.add_log('DOCK', 'Dock goal REJECTED by docking_server')
            return
        self.add_log('DOCK', 'Dock goal ACCEPTED')
        gh.get_result_async().add_done_callback(self._on_dock_result)

    def _on_dock_result(self, future):
        try:
            res = future.result().result
            self.add_log('DOCK', f'Dock result: success={res.success}, code={res.error_code}, msg="{res.error_msg}"')
        except Exception as exc:
            self.add_log('DOCK', f'Dock result error: {exc}')

    def send_undock(self):
        with self.lock:
            cli = self.undock_cli
        if cli is None or not cli.server_is_ready():
            self.add_log('DOCK', 'undock_robot action server not ready')
            return
        self.add_log('DOCK', 'Sending Undock goal')
        goal = UndockRobot.Goal()
        goal.max_undocking_time = 30.0
        fut = cli.send_goal_async(goal)
        fut.add_done_callback(self._on_undock_goal_resp)

    def _on_undock_goal_resp(self, future):
        try:
            gh = future.result()
        except Exception as exc:
            self.add_log('DOCK', f'Undock goal failed: {exc}')
            return
        self._undock_goal_handle = gh
        if not gh or not gh.accepted:
            self.add_log('DOCK', 'Undock goal REJECTED by docking_server')
            return
        self.add_log('DOCK', 'Undock goal ACCEPTED')
        gh.get_result_async().add_done_callback(self._on_undock_result)

    def _on_undock_result(self, future):
        try:
            res = future.result().result
            self.add_log('DOCK', f'Undock result: success={res.success}, code={res.error_code}, msg="{res.error_msg}"')
        except Exception as exc:
            self.add_log('DOCK', f'Undock result error: {exc}')

    def cancel_dock(self):
        self.add_log('DOCK', 'Cancel dock/undock requested')
        if self._dock_goal_handle is not None:
            self._dock_goal_handle.cancel_goal_async()
        if self._undock_goal_handle is not None:
            self._undock_goal_handle.cancel_goal_async()

    def send_estop(self, active: bool):
        self.add_log('UI', 'E-STOP triggered' if active else 'E-STOP reset sent')
        with self.lock:
            if self.estop_pub is not None:
                self.estop_pub.publish(Bool(data=active))

    def send_twist(self, vx, wz):
        msg = Twist()
        msg.linear.x = float(vx)
        msg.angular.z = float(wz)
        with self.lock:
            if self.cmd_pub is not None:
                self.cmd_pub.publish(msg)

    def send_lift(self, height):
        msg = Float64()
        msg.data = max(0.0, min(0.045, float(height)))
        with self.lock:
            if self.lift_pub is not None:
                self.lift_pub.publish(msg)

    def get_state(self):
        with self.lock:
            return {
                'ns': self.namespace,
                'pose': self.pose,
                'vel': self.vel,
                'lidar_min': self.lidar_min,
                'ir_luma': self.ir_luma,
                'top_plate_pos': self.top_plate_pos,
                'control_mode': self.control_mode,
                'dock_status': dict(self.dock_status),
            }


class TeachPendantGUI:
    def __init__(self, node: TeachPendantNode):
        self.node = node
        self.root = tk.Tk()
        self.root.title('Robo Teach Pendant')
        self.root.geometry('540x920')
        self.root.configure(bg='#1e222a')

        self.jog_vx = 0.0
        self.jog_wz = 0.0
        self.jog_active = False
        self.playback_active = False
        self.waypoints = []

        self.lin_speed = tk.DoubleVar(value=0.30)
        self.ang_speed = tk.DoubleVar(value=0.80)
        self.lift_target = tk.DoubleVar(value=0.0)
        self.safe_move_var = tk.BooleanVar(value=True)
        self.ns_var = tk.StringVar(value=node.namespace)

        self._build_ui()
        self._bind_keys()
        self._tick()

    def _build_ui(self):
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('TFrame', background='#1e222a')
        style.configure('TLabelframe', background='#282c34', foreground='#abb2bf')
        style.configure('TLabelframe.Label', background='#282c34', foreground='#61afef', font=('Sans', 10, 'bold'))
        style.configure('TLabel', background='#282c34', foreground='#dcdfe4', font=('Sans', 10))
        style.configure('Header.TLabel', background='#1e222a', foreground='#61afef', font=('Sans', 13, 'bold'))

        top = ttk.Frame(self.root, padding=8)
        top.pack(fill='x')
        ttk.Label(top, text='ROBO TEACH PENDANT', style='Header.TLabel').pack(side='left')
        ns_box = ttk.Frame(top)
        ns_box.pack(side='right')
        ttk.Label(ns_box, text='NS:', background='#1e222a', foreground='#abb2bf').pack(side='left', padx=(0, 4))
        ns_entry = ttk.Entry(ns_box, textvariable=self.ns_var, width=10)
        ns_entry.pack(side='left')
        tk.Button(ns_box, text='Apply', command=self._apply_ns, bg='#3e4451', fg='white', relief='flat').pack(side='left', padx=(4, 0))

        # E-STOP
        estop_row = ttk.Frame(self.root)
        estop_row.pack(fill='x', padx=10, pady=(0, 8))
        estop = tk.Button(
            estop_row, text='EMERGENCY STOP (Space)', command=self.emergency_stop,
            bg='#e06c75', fg='#ffffff', activebackground='#be5046',
            font=('Sans', 12, 'bold'), height=2, relief='raised'
        )
        estop.pack(side='left', fill='x', expand=True)
        tk.Button(
            estop_row, text='RESET E-STOP', command=self.reset_estop,
            bg='#98c379', fg='#1e222a', font=('Sans', 10, 'bold'), height=2
        ).pack(side='right', padx=(6, 0))

        # Jog Pad
        jog_frame = ttk.LabelFrame(self.root, text='Drive Jog (Hold Button or WASD / Arrows)', padding=8)
        jog_frame.pack(fill='x', padx=10, pady=4)
        pad = ttk.Frame(jog_frame)
        pad.pack()

        buttons = [
            ('↖', 0, 0, 1.0, 1.0), ('▲ FWD', 0, 1, 1.0, 0.0), ('↗', 0, 2, 1.0, -1.0),
            ('⟲ LEFT', 1, 0, 0.0, 1.0), ('STOP', 1, 1, 0.0, 0.0), ('RIGHT ⟳', 1, 2, 0.0, -1.0),
            ('↙', 2, 0, -1.0, -1.0), ('▼ REV', 2, 1, -1.0, 0.0), ('↘', 2, 2, -1.0, 1.0),
        ]
        for label, r, c, lx, az in buttons:
            bg = '#c678dd' if (lx == 0 and az == 0) else '#3b4048'
            btn = tk.Button(
                pad, text=label, width=9, height=2, bg=bg, fg='white',
                activebackground='#61afef', font=('Sans', 10, 'bold')
            )
            btn.grid(row=r, column=c, padx=4, pady=4)
            if lx == 0 and az == 0:
                btn.config(command=self.emergency_stop)
            else:
                btn.bind('<ButtonPress-1>', lambda _e, x=lx, z=az: self._start_jog(x, z))
                btn.bind('<ButtonRelease-1>', lambda _e: self._stop_jog())

        # Speed sliders
        spd = ttk.Frame(jog_frame)
        spd.pack(fill='x', pady=(6, 0))
        ttk.Label(spd, text='Linear (m/s):').grid(row=0, column=0, sticky='w')
        tk.Scale(spd, from_=0.05, to=0.80, resolution=0.05, orient='horizontal',
                 variable=self.lin_speed, bg='#282c34', fg='white', highlightthickness=0).grid(row=0, column=1, sticky='ew')
        ttk.Label(spd, text='Angular (rad/s):').grid(row=1, column=0, sticky='w')
        tk.Scale(spd, from_=0.20, to=2.00, resolution=0.10, orient='horizontal',
                 variable=self.ang_speed, bg='#282c34', fg='white', highlightthickness=0).grid(row=1, column=1, sticky='ew')
        spd.columnconfigure(1, weight=1)
        tk.Checkbutton(
            jog_frame,
            text='Safe Movement (LiDAR Obstacle Stop)',
            variable=self.safe_move_var,
            command=lambda: self.node.set_safe_movement(self.safe_move_var.get()),
            bg='#282c34', fg='#98c379', selectcolor='#1e222a',
            activebackground='#282c34', activeforeground='#98c379',
            highlightthickness=0, font=('Sans', 9, 'bold'),
        ).pack(anchor='w', pady=(4, 0))

        # Top Plate Lift
        lift_frame = ttk.LabelFrame(self.root, text='Top Plate Lift (0.000 - 0.045 m)', padding=8)
        lift_frame.pack(fill='x', padx=10, pady=4)
        lift_row = ttk.Frame(lift_frame)
        lift_row.pack(fill='x')
        tk.Scale(lift_row, from_=0.0, to=0.045, resolution=0.001, orient='horizontal',
                 variable=self.lift_target, command=lambda v: self.node.send_lift(float(v)),
                 bg='#282c34', fg='white', highlightthickness=0).pack(side='left', fill='x', expand=True)
        tk.Button(lift_row, text='Lower (0)', command=lambda: self._set_lift(0.0), bg='#3e4451', fg='white').pack(side='left', padx=4)
        tk.Button(lift_row, text='Raise (0.045)', command=lambda: self._set_lift(0.045), bg='#98c379', fg='#1e222a', font=('Sans', 9, 'bold')).pack(side='left')

        # Telemetry
        tel = ttk.LabelFrame(self.root, text='Live Telemetry & Sensors', padding=8)
        tel.pack(fill='x', padx=10, pady=4)
        self.tel_label = ttk.Label(tel, text='Waiting for ROS topics...', font=('Monospace', 9))
        self.tel_label.pack(anchor='w')

        # Autonomous Docking & Mode Controls
        dock_frame = ttk.LabelFrame(self.root, text='Autonomous Docking & Mode', padding=8)
        dock_frame.pack(fill='x', padx=10, pady=4)
        dock_row = ttk.Frame(dock_frame)
        dock_row.pack(fill='x', pady=(0, 4))
        ttk.Label(dock_row, text='Station:').pack(side='left')
        self.dock_station_var = tk.StringVar(value='dock_0')
        self.dock_station_cb = ttk.Combobox(dock_row, textvariable=self.dock_station_var, values=['dock_0'], width=10, state='readonly')
        self.dock_station_cb.pack(side='left', padx=(4, 8))
        tk.Button(dock_row, text='Dock', command=self._dock, bg='#61afef', fg='#1e222a', font=('Sans', 9, 'bold')).pack(side='left', padx=2)
        tk.Button(dock_row, text='Undock', command=self._undock, bg='#e5c07b', fg='#1e222a', font=('Sans', 9, 'bold')).pack(side='left', padx=2)
        tk.Button(dock_row, text='Cancel', command=self._cancel_dock, bg='#3e4451', fg='white').pack(side='left', padx=2)
        tk.Button(dock_row, text='MANUAL', command=lambda: self.node.request_mode('MANUAL'), bg='#98c379', fg='#1e222a', font=('Sans', 8, 'bold')).pack(side='right', padx=2)
        tk.Button(dock_row, text='CLR FAULT', command=self.node.reset_fault, bg='#d19a66', fg='#1e222a', font=('Sans', 8, 'bold')).pack(side='right', padx=2)
        self.dock_label = ttk.Label(dock_frame, text='Dock: IDLE | Progress: 0% | Marker: —', font=('Monospace', 9))
        self.dock_label.pack(anchor='w')
        self.idle_label = ttk.Label(dock_frame, text='Idle Timer: waiting...', font=('Monospace', 9))
        self.idle_label.pack(anchor='w')

        # Waypoints / Teach & Playback
        wp = ttk.LabelFrame(self.root, text='Teach & Playback Waypoints', padding=8)
        wp.pack(fill='x', padx=10, pady=4)
        self.wp_list = tk.Listbox(wp, height=4, bg='#1e222a', fg='#dcdfe4', font=('Monospace', 9))
        self.wp_list.pack(fill='x', pady=(0, 6))
        wp_btns = ttk.Frame(wp)
        wp_btns.pack(fill='x')
        tk.Button(wp_btns, text='Teach Pose', command=self._teach_pose, bg='#61afef', fg='#1e222a', font=('Sans', 9, 'bold')).pack(side='left', padx=(0, 4))
        tk.Button(wp_btns, text='Go To Selected', command=self._goto_selected, bg='#98c379', fg='#1e222a', font=('Sans', 9, 'bold')).pack(side='left', padx=4)
        tk.Button(wp_btns, text='Clear', command=self._clear_wps, bg='#3e4451', fg='white').pack(side='right')

        # Live Process Logs
        log_frame = ttk.LabelFrame(self.root, text='Process Logs', padding=8)
        log_frame.pack(fill='both', expand=True, padx=10, pady=4)
        log_box_row = ttk.Frame(log_frame)
        log_box_row.pack(fill='both', expand=True, pady=(0, 4))
        self.log_text = tk.Text(
            log_box_row, height=8, bg='#1e222a', fg='#dcdfe4',
            font=('Monospace', 8), state='disabled', wrap='word',
        )
        log_scroll = ttk.Scrollbar(log_box_row, orient='vertical', command=self.log_text.yview)
        self.log_text.configure(yscrollcommand=log_scroll.set)
        self.log_text.pack(side='left', fill='both', expand=True)
        log_scroll.pack(side='right', fill='y')
        tk.Button(log_frame, text='Clear Logs', command=self._clear_logs, bg='#3e4451', fg='white', font=('Sans', 8)).pack(anchor='e')

    def _bind_keys(self):
        self.root.bind('<space>', lambda _e: self.emergency_stop())
        keymap = {
            'w': (1.0, 0.0), 'Up': (1.0, 0.0),
            's': (-1.0, 0.0), 'Down': (-1.0, 0.0),
            'a': (0.0, 1.0), 'Left': (0.0, 1.0),
            'd': (0.0, -1.0), 'Right': (0.0, -1.0),
        }
        for key, (lx, az) in keymap.items():
            self.root.bind(f'<KeyPress-{key}>', lambda _e, x=lx, z=az: self._start_jog(x, z))
            self.root.bind(f'<KeyRelease-{key}>', lambda _e: self._stop_jog())

    def _apply_ns(self):
        self.emergency_stop()
        self.node.set_namespace(self.ns_var.get())

    def _start_jog(self, lx, az):
        self.playback_active = False
        self.jog_vx = lx * self.lin_speed.get()
        self.jog_wz = az * self.ang_speed.get()
        self.jog_active = True

    def _stop_jog(self):
        self.jog_active = False
        self.jog_vx = 0.0
        self.jog_wz = 0.0
        self.node.send_twist(0.0, 0.0)

    def _set_lift(self, val):
        self.lift_target.set(val)
        self.node.send_lift(val)

    def emergency_stop(self):
        self.playback_active = False
        self.jog_active = False
        self.jog_vx = 0.0
        self.jog_wz = 0.0
        self.node.send_twist(0.0, 0.0)
        self.node.send_estop(True)

    def reset_estop(self):
        self.node.send_estop(False)

    def _dock(self):
        self.jog_active = False
        self.playback_active = False
        self.node.send_dock(self.dock_station_var.get())

    def _undock(self):
        self.jog_active = False
        self.playback_active = False
        self.node.send_undock()

    def _cancel_dock(self):
        self.node.cancel_dock()

    def _teach_pose(self):
        st = self.node.get_state()
        x, y, yaw = st['pose']
        z = self.lift_target.get()
        self.waypoints.append((x, y, yaw, z))
        self.wp_list.insert('end', f'WP{len(self.waypoints)}: x={x:+.2f}m y={y:+.2f}m yaw={math.degrees(yaw):+.1f}° lift={z:.3f}m')

    def _clear_wps(self):
        self.waypoints.clear()
        self.wp_list.delete(0, 'end')
        self.node.add_log('UI', 'Cleared waypoints')

    def _clear_logs(self):
        self.log_text.configure(state='normal')
        self.log_text.delete('1.0', 'end')
        self.log_text.configure(state='disabled')

    def _goto_selected(self):
        sel = self.wp_list.curselection()
        if not sel:
            return
        tx, ty, _tyaw, tz = self.waypoints[sel[0]]
        self._set_lift(tz)
        self.playback_target = (tx, ty)
        self.playback_active = True

    def _tick(self):
        if self.jog_active:
            self.node.send_twist(self.jog_vx, self.jog_wz)
        elif self.playback_active:
            st = self.node.get_state()
            x, y, yaw = st['pose']
            tx, ty = self.playback_target
            dx, dy = tx - x, ty - y
            dist = math.hypot(dx, dy)
            if dist < 0.05:
                self.emergency_stop()
            else:
                heading_err = normalize_angle(math.atan2(dy, dx) - yaw)
                wz = max(-self.ang_speed.get(), min(self.ang_speed.get(), 1.8 * heading_err))
                vx = self.lin_speed.get() * min(1.0, dist * 2.0) if abs(heading_err) < 0.5 else 0.0
                self.node.send_twist(vx, wz)

        st = self.node.get_state()
        x, y, yaw = st['pose']
        vx, wz = st['vel']
        lidar_str = f"{st['lidar_min']:.2f} m" if st['lidar_min'] is not None else 'n/a'
        ir_str = f"{st['ir_luma']:.0f}/255" if st['ir_luma'] is not None else 'n/a'
        ns_disp = f"/{st['ns']}" if st['ns'] else '/ (default)'
        self.tel_label.config(
            text=(
                f"Namespace : {ns_disp}   |   Mode : {st['control_mode']}\n"
                f"Odom Pose : x={x:+.2f} m  y={y:+.2f} m  yaw={math.degrees(yaw):+.1f}°\n"
                f"Velocity  : vx={vx:+.2f} m/s  wz={wz:+.2f} rad/s\n"
                f"LiDAR Min : {lidar_str}   |   IR Luma : {ir_str}\n"
                f"Top Plate : {st['top_plate_pos']:.3f} m"
            )
        )
        ds = st['dock_status']
        stations = ds.get('stations')
        if isinstance(stations, list) and stations:
            self.dock_station_cb['values'] = stations
        prog = int(round(float(ds.get('progress', 0.0)) * 100))
        mk = 'YES' if ds.get('marker_detected') else 'NO'
        err = ds.get('failure_reason') or 'none'
        self.dock_label.config(text=f"Dock: {ds.get('state', 'IDLE')} | {prog}% | Marker: {mk} | Err: {err}")

        if ds.get('state') == 'DOCKED':
            self.idle_label.config(text='Idle Timer: DOCKED')
        elif not ds.get('auto_dock_on_idle', True):
            self.idle_label.config(text='Idle Timer: auto-dock disabled')
        elif ds.get('idle_timer_active'):
            el = float(ds.get('idle_elapsed_sec', 0.0))
            to = float(ds.get('idle_timeout_sec', 20.0))
            rem = float(ds.get('idle_remaining_sec', max(0.0, to - el)))
            self.idle_label.config(text=f'Idle Timer: {el:.1f}s / {to:.1f}s (Auto-dock in {rem:.1f}s)')
        else:
            owner = ds.get('owner', 'IDLE')
            reason = f'owner={owner}' if owner != 'IDLE' else f"mode={st['control_mode']}"
            self.idle_label.config(text=f'Idle Timer: paused ({reason})')

        logs = self.node.pop_logs()
        if logs:
            self.log_text.configure(state='normal')
            for line in logs:
                self.log_text.insert('end', line + '\n')
            self.log_text.see('end')
            self.log_text.configure(state='disabled')

        self.root.after(50, self._tick)

    def run(self):
        self.root.protocol('WM_DELETE_WINDOW', self._on_close)
        self.root.mainloop()

    def _on_close(self):
        self.emergency_stop()
        self.root.destroy()


def main(args=None):
    rclpy.init(args=args)
    node = TeachPendantNode()
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()
    try:
        gui = TeachPendantGUI(node)
        gui.run()
    finally:
        node.send_twist(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
