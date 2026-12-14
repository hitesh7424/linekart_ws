"""Publish the static map from the same file passed to Gazebo at launch."""

import json
from pathlib import Path
import xml.etree.ElementTree as ET

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


# Only forward geometry. Plugin settings, local paths and unrelated world
# contents should never be sent to a browser.
_CHILDREN = {
    'sdf': {'world'},
    'world': {'model', 'include'},
    'model': {'model', 'pose', 'link', 'include'},
    'link': {'pose', 'visual', 'collision'},
    'visual': {'pose', 'geometry'},
    'collision': {'pose', 'geometry'},
    'geometry': {'plane', 'box', 'cylinder', 'sphere'},
    'plane': {'size', 'normal'},
    'box': {'size'},
    'cylinder': {'radius', 'length'},
    'sphere': {'radius'},
}


def _geometry(node):
    attrs = {k: v for k, v in node.attrib.items()
             if k in ('name', 'degrees', 'relative_to', 'rotation_format')}
    result = ET.Element(node.tag, attrs)
    if node.tag in ('pose', 'size', 'normal', 'radius', 'length'):
        result.text = node.text
    for child in node:
        if child.tag in _CHILDREN.get(node.tag, ()):
            result.append(_geometry(child))
    return result


def world_message(path):
    root = ET.parse(path).getroot()
    if root.tag != 'sdf' or root.find('world') is None:
        raise ValueError('Expected an SDF world')
    return String(data=json.dumps({
        'name': path.name,
        'sdf': ET.tostring(_geometry(root), encoding='unicode'),
    }))


def main(args=None):
    rclpy.init(args=args)
    node = Node('dashboard_world')
    try:
        path = Path(node.declare_parameter('world_file', '').value)
        message = world_message(path)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        publisher = node.create_publisher(String, '/linekart/world', qos)
        publisher.publish(message)
        node.get_logger().info(f'Dashboard world: {path.name}')
        rclpy.spin(node)
    except (OSError, ET.ParseError, ValueError) as exc:
        node.get_logger().error(f'Cannot read dashboard world: {exc}')
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
