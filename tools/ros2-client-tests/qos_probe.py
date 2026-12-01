"""File-controlled test ROS node; no production traffic conversion or extra network service."""
from pathlib import Path
import json
import os
import math
import time
import traceback

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, LivelinessPolicy, qos_check_compatible
from rclpy.utilities import get_rmw_implementation_identifier
from rclpy.serialization import serialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path('/results')
last_id = None
resources = {}
rclpy.init()
node = rclpy.create_node('native_qos_acceptance')


def save(name, value):
    target = ROOT / name
    temp = target.with_suffix('.tmp')
    temp.write_text(json.dumps(value, ensure_ascii=False, indent=2))
    temp.replace(target)


def profile(name):
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, liveliness=LivelinessPolicy.AUTOMATIC, depth=1024 if name == 'test_reliable' else 1,
        reliability=ReliabilityPolicy.BEST_EFFORT if name in ('telemetry', 'image') else ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if name == 'retained' else DurabilityPolicy.VOLATILE)


def qos_data(qos):
    return dict(reliability=qos.reliability.name, durability=qos.durability.name,
                history=qos.history.name, depth=qos.depth, liveliness=qos.liveliness.name)


def view(message):
    if hasattr(message, 'commands'):
        position = message.commands[0].target_position if message.commands else None
        if position is not None and not math.isfinite(position): position = str(position)
        return dict(sequence=message.header.stamp.sec, position=position)
    if hasattr(message, 'format'):
        return dict(sequence=message.header.stamp.sec, format=message.format, data=list(message.data))
    if hasattr(message, 'position'):
        return dict(sequence=message.header.stamp.sec, name=list(message.name), position=list(message.position), velocity=list(message.velocity))
    return dict(data=message.data)


def message_for(kind, value):
    message = get_message(kind)()
    if kind == 'std_msgs/msg/String':
        message.data = str(value)
    elif kind == 'std_msgs/msg/UInt64':
        message.data = int(value)
    else:
        message.header.stamp.sec = int(value)
        if kind == 'ftservo_ros/msg/MotorCommands':
            from ftservo_ros.msg import MotorCommand
            message.commands = [MotorCommand(motor_id=1, target_position=0.37)]
        elif kind == 'sensor_msgs/msg/JointState':
            message.name, message.position, message.velocity = ['hip'], [0.37], [-0.125]
        elif kind == 'sensor_msgs/msg/CompressedImage':
            message.format, message.data = 'jpeg', [255, 216, int(value) % 256, 255, 217]
        else:
            raise ValueError(kind)
    return message


def received(record, message):
    assert len(record['received']) < 2048, 'Test receive buffer overflow'
    record['received'].append(view(message))


def execute(command):
    op = command['op']
    if op in ('publisher', 'subscriber'):
        name = command['name']
        assert name not in resources, name
        record = dict(topic=command['topic'], type=command['type'], profile=command['profile'], received=[], published=[])
        record['qos'] = profile(command['profile'])
        kind = get_message(record['type'])
        if op == 'publisher':
            record['handle'] = node.create_publisher(kind, record['topic'], record['qos'])
        else:
            record['handle'] = node.create_subscription(kind, record['topic'], lambda message: received(record, message), record['qos'])
        record['kind'] = op
        resources[name] = record
        return dict(qos=qos_data(record['qos']))
    if op == 'close':
        record = resources.pop(command['name'])
        (node.destroy_publisher if record['kind'] == 'publisher' else node.destroy_subscription)(record['handle'])
        return {}
    if op == 'motor_message':
        from ftservo_ros.msg import MotorCommand, MotorCommands
        value = command['message']
        message = MotorCommands()
        message.header.frame_id = value['header']['frame_id']
        message.header.stamp.sec = value['header']['stamp']['sec']
        message.header.stamp.nanosec = value['header']['stamp']['nanosec']
        def number(value):
            return {'$NaN': float('nan'), '$Infinity': float('inf'), '$-Infinity': -float('inf')}.get(value, value) if isinstance(value, str) else value
        message.commands = [MotorCommand(**{key: float(number(item)) if key.startswith('target_') else number(item) for key, item in fields.items()}) for fields in value['commands']]
        record = resources[command['name']]
        record['handle'].publish(message)
        record['published'].append(view(message))
        return dict(bytes=len(serialize_message(message)), published=len(record['published']))
    if op in ('publish', 'series'):
        record = resources[command['name']]
        values = command['values'] if op == 'series' else [command['value']]
        for value in values:
            message = message_for(record['type'], value)
            record['handle'].publish(message)
            record['published'].append(view(message))
            record['lastHex'] = serialize_message(message).hex()
            deadline = time.monotonic() + 0.05
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.005)
        return dict(published=record['published'], hex=record['lastHex'])
    if op == 'status':
        return {name: dict(topic=record['topic'], qos=qos_data(record['qos']), received=record['received'],
            published=record['published'], matches=(record['handle'].get_subscription_count() if record['kind'] == 'publisher' else node.count_publishers(record['topic'])))
            for name, record in resources.items()}
    if op == 'graph':
        return {kind: [dict(node=info.node_name, namespace=info.node_namespace, type=info.topic_type, qos=qos_data(info.qos_profile))
            for info in getter(command['topic'])] for kind, getter in [('publishers', node.get_publishers_info_by_topic), ('subscribers', node.get_subscriptions_info_by_topic)]}
    if op == 'compatibility':
        compatibility, reason = qos_check_compatible(resources[command['publisher']]['qos'], resources[command['subscriber']]['qos'])
        return dict(compatibility=compatibility.name, reason=reason)
    raise ValueError(op)


save('qos-ready.json', dict(distro='humble', domain=os.environ['ROS_DOMAIN_ID'], rmw=get_rmw_implementation_identifier()))
try:
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.02)
        filename = ROOT / 'qos-command.json'
        if not filename.exists():
            continue
        command = json.loads(filename.read_text())
        if command['id'] == last_id:
            continue
        last_id = command['id']
        try:
            save('qos-result.json', dict(id=last_id, result=execute(command)))
        except Exception:
            save('qos-result.json', dict(id=last_id, error=traceback.format_exc()))
finally:
    node.destroy_node()
    rclpy.shutdown()
