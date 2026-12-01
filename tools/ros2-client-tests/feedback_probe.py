"""Test-only ROS feedback consumer. JPEG decoding happens on this ROS host."""
from pathlib import Path
import hashlib
import io
import json
import os
import sys
import time
import traceback

sys.path.insert(0, '/tmp/feedback-pillow')
from PIL import Image, __version__ as pillow_version
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.utilities import get_rmw_implementation_identifier
from sensor_msgs.msg import JointState, CompressedImage
from ftservo_ros.msg import MotorCommand, MotorCommands

ROOT = Path('/results')
resources = {}
last_id = None
rclpy.init()
node = rclpy.create_node('native_feedback_acceptance')


def save(name, value):
    target = ROOT / name
    temporary = target.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, indent=2))
    temporary.replace(target)


def header(message):
    return dict(stamp=dict(sec=message.header.stamp.sec, nanosec=message.header.stamp.nanosec), frame_id=message.header.frame_id)


def received(record, kind, message):
    try:
        if kind == 'joint_states':
            value = dict(header=header(message), name=list(message.name), position=list(message.position), velocity=list(message.velocity), effort=list(message.effort))
        else:
            jpeg = bytes(message.data)
            image = Image.open(io.BytesIO(jpeg))
            image.load()  # Full decode, not just SOI/header inspection.
            value = dict(header=header(message), format=message.format, width=image.width, height=image.height,
                         image_format=image.format, mode=image.mode, bytes=len(jpeg), sha256=hashlib.sha256(jpeg).hexdigest())
            filename = '%s-image-%d-%d.jpg' % (record['name'], message.header.stamp.sec, message.header.stamp.nanosec)
            (ROOT / filename).write_bytes(jpeg)
            value['file'] = filename
        value['receivedMonotonic'] = time.monotonic()
        record[kind].append(value)
        # Explicit bounded diagnostic history, DDS depth remains one.
        del record[kind][:-256 if kind == 'joint_states' else -32]
        record['counts'][kind] += 1
    except Exception:
        record['errors'].append(traceback.format_exc())
        del record['errors'][:-32]


def execute(command):
    op = command['op']
    if op == 'add':
        name, namespace = command['name'], command['namespace']
        assert name not in resources
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
        record = dict(name=name, namespace=namespace, joint_states=[], image=[], counts=dict(joint_states=0, image=0), errors=[])
        record['jointHandle'] = node.create_subscription(JointState, namespace + '/joint_states', lambda message: received(record, 'joint_states', message), qos)
        record['imageHandle'] = node.create_subscription(CompressedImage, namespace + '/camera/image_raw/compressed', lambda message: received(record, 'image', message), qos)
        record['motorHandle'] = node.create_publisher(MotorCommands, namespace + '/motors/commands', QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
        resources[name] = record
        return {}
    if op == 'motor':
        value = command['message']
        message = MotorCommands()
        message.header.frame_id = value['header']['frame_id']
        message.header.stamp.sec = int(value['header']['stamp']['sec'])
        message.header.stamp.nanosec = int(value['header']['stamp']['nanosec'])
        message.commands = [MotorCommand(**{key: float(item) if key.startswith('target_') else item for key, item in entry.items()}) for entry in value['commands']]
        resources[command['name']]['motorHandle'].publish(message)
        return {}
    if op == 'suspend':
        # Deliberately stop the ROS executor, retaining only DDS KEEP_LAST depth 1.
        time.sleep(float(command['seconds']))
        return dict(suspended=float(command['seconds']))
    if op == 'clear':
        for record in resources.values():
            record['joint_states'].clear()
            record['image'].clear()
            record['counts'] = dict(joint_states=0, image=0)
        return {}
    if op == 'status':
        return {name: {key: value for key, value in record.items() if not key.endswith('Handle')} | dict(
            motorMatches=record['motorHandle'].get_subscription_count(),
            jointPublishers=node.count_publishers(record['namespace'] + '/joint_states'),
            imagePublishers=node.count_publishers(record['namespace'] + '/camera/image_raw/compressed')) for name, record in resources.items()}
    if op == 'graph':
        return dict(topics=node.get_topic_names_and_types(), use_sim_time=node.get_parameter('use_sim_time').value)
    raise ValueError(op)


save('feedback-ready.json', dict(rmw=get_rmw_implementation_identifier(), domain=os.environ['ROS_DOMAIN_ID'], pillow=pillow_version))
try:
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.01)
        filename = ROOT / 'feedback-command.json'
        if not filename.exists():
            continue
        command = json.loads(filename.read_text())
        if command['id'] == last_id:
            continue
        last_id = command['id']
        try:
            save('feedback-result.json', dict(id=last_id, result=execute(command)))
        except Exception:
            save('feedback-result.json', dict(id=last_id, error=traceback.format_exc()))
finally:
    node.destroy_node()
    rclpy.shutdown()
