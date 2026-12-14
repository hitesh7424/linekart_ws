"""Single-operator manual control on the line follower's serialized executor."""

import json
import math
from time import monotonic_ns

from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from std_msgs.msg import String


def milliseconds():
    return monotonic_ns() // 1_000_000


# Allow several missed 10 Hz updates. The browser echoes the controller's
# tick so delayed frames can't extend the lease by their time in transit.
TIMEOUT_MS = 450
MAX_MANUAL = 5.0


class Pendant:
    def __init__(self, node):
        self.node = node
        self.owner = ''
        self.hold = False
        self.deadline = 0
        self.revoked = -1
        self.odom_at = -TIMEOUT_MS
        self.state = node.create_publisher(String, 'pendant/state', 1)
        node.create_subscription(String, 'pendant/command', self.command, 1)
        node.create_timer(0.1, self.update, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def observe_odom(self):
        self.odom_at = milliseconds()

    def revoke(self):
        self.owner = ''
        self.revoked = milliseconds()
        self.node.is_moving = False

    def expire(self, now):
        if self.owner and (now >= self.deadline or now - self.odom_at >= TIMEOUT_MS
                           or self.node.battery_pct <= 0.0 or self.node.sim_stop_fault):
            self.revoke()
            self.node.stop_robot()

    def update(self):
        now = milliseconds()
        self.expire(now)
        self.state.publish(String(data=json.dumps({
            'tick': now, 'owner': self.owner, 'goal': self.node.active_goal_name,
            'home_station': self.node.get_parameter('home_station').value,
            'stop_fault': self.node.sim_stop_fault or ('battery_dead' if self.node.battery_pct <= 0.0 else ''),
            'line_lost': self.node.sim_line_lost,
        })))

    def command(self, message):
        now = milliseconds()
        self.expire(now)
        try:
            data = json.loads(message.data)
        except (ValueError, RecursionError):
            return
        if not isinstance(data, dict):
            return
        action = data.get('action')
        owner = data.get('owner')
        if action == 'stop' or (action == 'release' and self.owner and owner == self.owner):
            self.hold = True
            self.node._set_named_goal('stop')
            return

        tick = data.get('tick')
        if (type(tick) is not int or not 0 <= now - tick < TIMEOUT_MS
                or now - self.odom_at >= TIMEOUT_MS
                or not isinstance(owner, str) or not 1 <= len(owner) <= 64):
            return

        if self.node.sim_stop_fault or self.node.battery_pct <= 0.0:
            return
        if action == 'arm' and not self.owner and tick > self.revoked:
            self.node._set_named_goal('stop')
            self.hold = True
            self.owner = owner
            self.deadline = tick + TIMEOUT_MS
        elif action == 'drive' and owner == self.owner and tick + TIMEOUT_MS >= self.deadline:
            linear, angular = data.get('linear'), data.get('angular')
            if not all(type(v) in (int, float) and abs(v) <= MAX_MANUAL
                       for v in (linear, angular)):
                self.revoke()
                self.node.stop_robot()
                return
            self.deadline = tick + TIMEOUT_MS
            twist = Twist()
            for vector, axis, value, parameter in (
                (twist.linear, 'x', linear, 'manual_max_linear_vel'),
                (twist.angular, 'z', angular, 'manual_max_angular_vel'),
            ):
                limit = max(0., float(self.node.get_parameter(parameter).value))
                setattr(vector, axis, math.copysign(min(abs(value), limit), value))
            self.node.is_moving = bool(twist.linear.x or twist.angular.z)
            self.node.cmd_pub.publish(twist)
