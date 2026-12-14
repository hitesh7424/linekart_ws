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
    LineFollower._image_callback(rig.node, None)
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
