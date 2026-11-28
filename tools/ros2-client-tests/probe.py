"""Test-only ROS nodes. All production traffic uses the unchanged native bridge."""
import argparse
import json
from pathlib import Path
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from std_msgs.msg import String


def save(filename, value):
    target = Path(filename)
    temporary = target.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2))
    temporary.replace(target)


parser = argparse.ArgumentParser()
parser.add_argument('mode', choices=['base', 'publish', 'string', 'extension'])
parser.add_argument('--namespace', required=True)
parser.add_argument('--output', required=True)
parser.add_argument('--topic')
parser.add_argument('--text', default='after-close')
parser.add_argument('--timeout', type=float, default=40)
args = parser.parse_args()
rclpy.init()
node = rclpy.create_node('client_test_' + args.mode)
qos = QoSProfile(depth=1024, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
state = {'ready': True, 'received': {}, 'published': [], 'status': 'RUNNING'}
subscriptions = []
publishers = []


def received(topic, message):
    state['received'].setdefault(topic, []).append(message.data)
    assert len(state['received'][topic]) <= 1024
    save(args.output, state)


try:
    if args.mode == 'base':
        topics = [args.namespace + '/from_ros/one', args.namespace + '/from_ros/two', args.namespace.rsplit('/nested/sim', 1)[0] + '/absolute']
        publishers = [node.create_publisher(String, topic, qos) for topic in topics]
        for suffix in ['/to_ros/one', '/to_ros/two']:
            topic = args.namespace + suffix
            subscriptions.append(node.create_subscription(String, topic, lambda message, t=topic: received(t, message), qos))
        save(args.output, state)
        deadline = time.monotonic() + args.timeout
        next_send, sequence = time.monotonic() + 1.5, 0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.02)
            if time.monotonic() >= next_send and sequence < 10:
                for index, publisher in enumerate(publishers):
                    value = f'ROS:{index}:{sequence}:Панда 🐼'
                    publisher.publish(String(data=value))
                    state['published'].append({'topic': topics[index], 'data': value})
                sequence += 1
                next_send += 0.15
                save(args.output, state)
            if sequence == 10 and all(len(state['received'].get(args.namespace + suffix, [])) >= 5 for suffix in ['/to_ros/one', '/to_ros/two']):
                break
        assert sequence == 10 and sum(map(len, state['received'].values())) == 10, state
    elif args.mode == 'publish':
        publisher = node.create_publisher(String, args.topic, qos)
        until = time.monotonic() + 2
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.02)
        publisher.publish(String(data=args.text))
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.02)
        state['published'] = [args.text]
    else:
        if args.mode == 'string':
            message_type = String
            message = String(data='Новый топик после запуска')
            suffix = '/extension_string'
            def receive_ack(value):
                assert value.data == 'ack:' + message.data
                state['received']['ack'] = [value.data]
        else:
            from browser_test_interfaces.msg import Envelope
            message_type = Envelope
            message = Envelope()
            message.header.stamp.sec, message.header.stamp.nanosec = 123, 456789012
            message.header.frame_id = 'Панда 🐼'
            message.payload.x, message.payload.y, message.payload.z = 0.37, -0.125, 1.5
            message.token = 18446744073709551614
            message.data = [0, 128, 255]
            message.counters = [9007199254740993, 18446744073709551615]
            suffix = '/extension_type'
            def receive_ack(value):
                assert value.header == message.header and value.payload == message.payload
                assert value.token == 18446744073709551615
                assert list(value.data) == list(message.data) and list(value.counters) == list(message.counters)
                state['received']['ack'] = [{'token': str(value.token), 'counters': [str(item) for item in value.counters],
                    'data': list(value.data), 'frame': value.header.frame_id, 'nestedX': value.payload.x}]
        publisher = node.create_publisher(message_type, args.namespace + suffix, qos)
        subscriptions.append(node.create_subscription(message_type, args.namespace + suffix + '_ack', receive_ack, qos))
        save(args.output, state)
        deadline = time.monotonic() + args.timeout
        next_send = time.monotonic() + 2
        while time.monotonic() < deadline and not state['received']:
            rclpy.spin_once(node, timeout_sec=0.02)
            if time.monotonic() >= next_send:
                publisher.publish(message)
                next_send += 0.5
        assert state['received'], 'ROS did not receive browser acknowledgement'
    state['status'] = 'PASS'
finally:
    save(args.output, state)
    node.destroy_node()
    rclpy.shutdown()
