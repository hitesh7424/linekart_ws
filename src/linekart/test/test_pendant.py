"""Exercise the line follower and pendant with ROS messages but no ROS graph."""

import json
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from std_msgs.msg import String

from linekart.control import pendant
from linekart.control.line_follower import LineFollower


@pytest.fixture
def rig(monkeypatch):
    now = [1000]
    monkeypatch.setattr(pendant, 'milliseconds', lambda: now[0])
    node = Mock()
    node.get_parameter.return_value.value = 0.3
    node._set_named_goal = lambda goal: LineFollower._set_named_goal(node, goal)
    node.stop_robot = lambda: LineFollower.stop_robot(node)
    node.active_goal_name = 'loop'
    node.current_job = None
    node.battery_pct = 87.
    node.battery_before_fault = None
    node.sim_stop_fault = ''
    node.sim_line_lost = False
    node.pendant = pendant.Pendant(node)
    control = node.pendant

    def command(action, owner='one', tick=None, linear=0., angular=0.):
        control.command(String(data=json.dumps({
            'action': action, 'owner': owner,
            'tick': now[0] if tick is None else tick,
            'linear': linear, 'angular': angular,
        })))

    def speeds():
        msg = node.cmd_pub.publish.call_args.args[0]
        return msg.linear.x, msg.angular.z

    return SimpleNamespace(node=node, pendant=control, now=now, send=command, speeds=speeds)


def test_manual_ranges_are_independent_of_autonomous_limits(rig):
    limits = {'manual_max_linear_vel': 5., 'manual_max_angular_vel': 5.}
    rig.node.get_parameter.side_effect = lambda key: SimpleNamespace(value=limits[key])
    rig.pendant.observe_odom()
    rig.send('arm')
    for linear, angular in [(5., 0.), (0., -5.), (-5., 0.), (0., 5.), (0., 0.)]:
        rig.send('drive', linear=linear, angular=angular)
        assert rig.speeds() == (linear, angular)
    rig.send('drive', linear=5.01)
    assert rig.speeds() == (0., 0.) and not rig.pendant.owner


@pytest.mark.parametrize('fault', ['collision', 'estop', 'battery_dead'])
def test_simulated_stop_revokes_manual_and_blocks_restart(rig, fault):
    rig.pendant.observe_odom()
    rig.send('arm')
    rig.send('drive', linear=0.2)
    LineFollower._failsafe_callback(rig.node, String(data=fault))
    assert not rig.pendant.owner and rig.pendant.hold
    assert rig.speeds() == (0., 0.)
    rig.now[0] += 10
    rig.send('arm')
    rig.send('drive', linear=0.2)
    rig.node._set_named_goal('loop')
    assert not rig.pendant.owner and rig.node.active_goal_name is None
    rig.pendant.update()
    state = json.loads(rig.pendant.state.publish.call_args.args[0].data)
    assert state['stop_fault'] == fault
    LineFollower._failsafe_callback(rig.node, String(data='clear'))
    rig.send('arm', tick=1000)
    assert not rig.node.sim_stop_fault and rig.pendant.hold and not rig.pendant.owner
    assert rig.node.battery_pct == 87.
    assert rig.speeds() == (0., 0.)


def test_simulated_low_battery_and_line_loss(rig):
    rig.node.get_parameter.return_value.value = 15.
    LineFollower._failsafe_callback(rig.node, String(data='battery_down'))
    assert rig.node.battery_pct == 14.
    LineFollower._failsafe_callback(rig.node, String(data='line_lost'))
    assert rig.node.sim_line_lost
    LineFollower._failsafe_callback(rig.node, String(data='clear'))
    assert not rig.node.sim_line_lost and rig.node.battery_pct == 87.


def test_return_home_parks_at_configured_station(rig):
    node = rig.node
    node.get_parameter.return_value.value = 'charging_4'
    node.current_xy = (0., 0.)
    node._nearest_graph_node = lambda x, y: LineFollower._nearest_graph_node(node, x, y)
    node._set_named_goal('return_home')
    assert node.active_goal_name == 'charging_4'
    assert node.route[-1] == 'chg_bay_4' and node.auto_paused
    node._set_named_goal('assembly')
    assert not node.auto_paused


def test_manual_ownership_and_release(rig):
    rig.send('arm')
    assert not rig.pendant.owner  # No odometry
    rig.pendant.observe_odom()
    rig.send('arm')
    assert rig.node.active_goal_name is None
    assert rig.speeds() == (0., 0.)
    rig.send('drive', linear=-0.15)
    assert rig.speeds() == (-0.15, 0.)
    rig.send('arm', 'two')
    rig.send('drive', 'two', linear=0.1)
    rig.send('release', 'two')
    rig.node._set_named_goal('loop')
    LineFollower._set_point_goal(rig.node, 0., 0.)
    LineFollower._ir_callback(rig.node, SimpleNamespace(width=8, height=1))
    rig.node._compressed_to_bgr.return_value = SimpleNamespace(shape=(480, 640, 3))
    LineFollower._image_callback(rig.node, SimpleNamespace(header=None))
    rig.node._publish_debug.assert_called_once()
    assert rig.node.active_goal_name is None
    assert rig.pendant.owner == 'one'
    assert rig.speeds() == (-0.15, 0.)
    rig.send('drive', angular=0.6)
    assert rig.speeds() == (0., 0.3)  # Lower configured limit wins
    rig.send('release')
    assert not rig.pendant.owner and rig.pendant.hold
    assert rig.speeds() == (0., 0.)
    rig.node._set_named_goal('loop')
    assert rig.node.active_goal_name == 'loop' and not rig.pendant.hold


@pytest.mark.parametrize('reason', ['command', 'odom', 'invalid', 'stop', 'external'])
def test_stop_and_late_frames(rig, reason):
    rig.pendant.observe_odom()
    rig.send('arm')
    rig.send('drive', linear=0.2)
    assert rig.speeds() == (0.2, 0.)
    rig.now[0] += 300
    if reason == 'command':
        rig.pendant.observe_odom()
        rig.send('drive', linear=0.1, tick=999)  # older than accepted tick
        assert rig.speeds() == (0.2, 0.)
    elif reason == 'odom':
        rig.send('drive', linear=0.1)
    elif reason == 'invalid':
        rig.send('drive', angular=float('nan'))
    elif reason == 'external':
        rig.node._set_named_goal('stop')
    else:
        rig.send('stop', 'two')
    rig.now[0] += 151
    rig.pendant.update()
    rig.pendant.observe_odom()
    rig.send('arm', tick=1000)
    rig.send('drive', linear=0.3)
    assert not rig.pendant.owner
    assert rig.speeds() == (0., 0.)


def test_factory_dispatch_and_stop(rig):
    from linekart.control.factory import FACTORY_STATIONS, GRAPH_NODES

    node = rig.node
    node.current_xy = GRAPH_NODES['chg_bay_1']
    node._nearest_graph_node = lambda x, y: LineFollower._nearest_graph_node(node, x, y)
    for station, target in FACTORY_STATIONS.items():
        LineFollower._goal_str_callback(node, String(data=station))
        assert node.route[0] == 'chg_bay_1'
        assert node.route[-1] == target
        assert node.active_goal_name == station
        rig.send('stop')
        assert not node.route and node.active_goal_name is None
        assert rig.pendant.hold

    LineFollower._set_point_goal(node, -2.1, -0.05)
    assert node.active_goal_name == 'o_t_m2' and not rig.pendant.hold
    LineFollower._set_point_goal(node, 0.1, -0.05)
    assert node.active_goal_name == 'assembly'
