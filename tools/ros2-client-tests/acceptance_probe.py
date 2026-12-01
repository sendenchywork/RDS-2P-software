"""Test-only ROS load/failure peer. Monotonic timestamps remain on this process.

Raw measurements are streamed to bounded-duration JSONL files rather than retained
in a production queue. No application transport conversion is provided here.
"""
from pathlib import Path
from io import BytesIO
import json
import os
import sys
import time
import traceback

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.utilities import get_rmw_implementation_identifier
from std_msgs.msg import String
from sensor_msgs.msg import JointState, CompressedImage
from ftservo_ros.msg import MotorCommand, MotorCommands

sys.path.insert(0, '/tmp/feedback-pillow')

ROOT = Path('/results')
rclpy.init()
node = rclpy.create_node('native_fault_load_acceptance')
namespace = os.environ['ACCEPTANCE_NAMESPACE'].rstrip('/')
reliable = QoSProfile(depth=1024, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE)
sensor = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE)
motors = node.create_publisher(MotorCommands, namespace + '/motors/commands', reliable)
roundtrip = node.create_publisher(String, namespace + '/acceptance/roundtrip', reliable)
last_request = None
active = None
serial = 0


def save(name, value):
    target = ROOT / name
    temporary = target.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2))
    temporary.replace(target)


def motor_message(value):
    message = MotorCommands()
    message.header.frame_id = value.get('header', {}).get('frame_id', '')
    stamp = value.get('header', {}).get('stamp', {})
    message.header.stamp.sec = stamp.get('sec', 0)
    message.header.stamp.nanosec = stamp.get('nanosec', 0)
    message.commands = [MotorCommand(**{key: float(item) if key.startswith('target_') else item
        for key, item in fields.items()}) for fields in value['commands']]
    return message


def raw(kind, **fields):
    if active:
        active['raw'].write(json.dumps(dict(kind=kind, elapsed=time.monotonic() - active['start'], **fields)) + '\n')


def ack(message):
    if not active:
        return
    now = time.monotonic()
    sequence = message.data
    if sequence not in active['sent']:
        active['unexpected'].append(sequence)
        raw('unexpected_ack', sequence=sequence)
        return
    if sequence in active['received']:
        active['duplicates'].append(sequence)
    active['received'].add(sequence)
    latency = (now - active['sent'][sequence]) * 1000
    if active['sent'][sequence] >= active['start'] + 10:
        active['latencies'].append(latency)
    raw('ack', sequence=sequence, latencyMs=latency)


def joint(message):
    if not active:
        return
    elapsed = time.monotonic() - active['start']
    stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
    if elapsed <= active['duration']:
        if elapsed >= 10:
            active['joints'].append((elapsed, stamp))
            if not active['minPosition']:
                active['minPosition'] = list(message.position)
                active['maxPosition'] = list(message.position)
            else:
                active['minPosition'] = [min(a, b) for a, b in zip(active['minPosition'], message.position)]
                active['maxPosition'] = [max(a, b) for a, b in zip(active['maxPosition'], message.position)]
        if len(message.name) != 12 or len(message.position) != 12 or len(message.velocity) != 12 or message.effort:
            active['errors'].append('JointState contract')
        raw('joint', modelTime=stamp, name=list(message.name), position=list(message.position), velocity=list(message.velocity))


def image(message):
    if not active:
        return
    elapsed = time.monotonic() - active['start']
    if elapsed > active['duration']:
        return
    try:
        from PIL import Image
        with Image.open(BytesIO(bytes(message.data))) as picture:
            picture.load()
            width, height = picture.size
            assert width > 0 and height > 0 and picture.format == 'JPEG'
        assert message.format == 'jpeg'
        if elapsed >= 10:
            active['images'].append(elapsed)
        raw('image', width=width, height=height, bytes=len(message.data))
    except Exception:
        active['errors'].append(traceback.format_exc())


node.create_subscription(String, namespace + '/acceptance/ack', ack, reliable)
node.create_subscription(JointState, namespace + '/joint_states', joint, sensor)
node.create_subscription(CompressedImage, namespace + '/camera/image_raw/compressed', image, sensor)


def percentile(values, percent):
    ordered = sorted(values)
    if not ordered:
        return None
    return ordered[min(len(ordered) - 1, int((len(ordered) - 1) * percent))]


def status():
    if not active:
        return dict(active=False, motorMatches=motors.get_subscription_count(), roundtripMatches=roundtrip.get_subscription_count())
    elapsed = time.monotonic() - active['start']
    joints = active['joints']
    ratio = ((joints[-1][1] - joints[0][1]) / (joints[-1][0] - joints[0][0])) if len(joints) > 1 else None
    return dict(active=True, done=elapsed >= active['duration'] + 5, elapsed=elapsed, duration=active['duration'],
        motorMatches=motors.get_subscription_count(), roundtripMatches=roundtrip.get_subscription_count(),
        motorPublished=active['motorCount'], roundtripSent=len(active['sent']), roundtripReceived=len(active['received']),
        missing=sorted(set(active['sent']) - active['received']), duplicates=active['duplicates'], unexpected=active['unexpected'],
        jointCount=len(joints), imageCount=len(active['images']), jointHz=len(joints) / (active['duration'] - 10),
        cameraHz=len(active['images']) / (active['duration'] - 10), modelRatio=ratio,
        maxJointMotion=max((b - a for a, b in zip(active['minPosition'], active['maxPosition'])), default=0),
        p95Ms=percentile(active['latencies'], .95), p99Ms=percentile(active['latencies'], .99), errors=active['errors'])


def execute(command):
    global active, serial
    operation = command['op']
    if operation == 'status':
        return status()
    if operation == 'motor':
        motors.publish(motor_message(command['message']))
        return dict(published=True)
    if operation == 'roundtrip':
        # Fault checks use a fresh short recording session; identical code path as load.
        if not active:
            raise ValueError('Start a recording before sending roundtrip')
        serial += 1
        sequence = 'probe:' + str(serial)
        active['sent'][sequence] = time.monotonic()
        roundtrip.publish(String(data=sequence))
        return dict(sequence=sequence)
    if operation == 'start':
        if active:
            active['raw'].close()
        duration = float(command.get('duration', 300))
        assert 10 < duration <= 300
        serial = 0
        active = dict(start=time.monotonic(), duration=duration, auto=command.get('auto', True),
            raw=(ROOT / command['file']).open('w'), sent={}, received=set(), latencies=[], joints=[], images=[],
            duplicates=[], unexpected=[], errors=[], minPosition=[], maxPosition=[], motorCount=0, nextMotor=0., nextRoundtrip=0., message=command['message'])
        return dict(started=True)
    if operation == 'stop':
        result = status()
        if active:
            active['raw'].flush()
            active['raw'].close()
        active = None
        return result
    raise ValueError(operation)


save('acceptance-ready.json', dict(rmw=get_rmw_implementation_identifier(), namespace=namespace))
try:
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.001)
        if active and active['auto']:
            elapsed = time.monotonic() - active['start']
            if elapsed < active['duration']:
                if elapsed >= active['nextMotor']:
                    value = motor_message(active['message'])
                    # A bounded alternating target keeps real motion active through the run.
                    value.commands[0].target_position += .02 if (int(elapsed) % 2) else 0.
                    motors.publish(value)
                    active['motorCount'] += 1
                    raw('motor', sequence=active['motorCount'])
                    active['nextMotor'] += .02
                if elapsed >= active['nextRoundtrip']:
                    serial += 1
                    sequence = str(serial)
                    active['sent'][sequence] = time.monotonic()
                    roundtrip.publish(String(data=sequence))
                    raw('send', sequence=sequence)
                    active['nextRoundtrip'] += .1
            elif elapsed >= active['duration'] + 5:
                active['raw'].flush()
        file = ROOT / 'acceptance-command.json'
        if not file.exists():
            continue
        command = json.loads(file.read_text())
        if command['id'] == last_request:
            continue
        last_request = command['id']
        try:
            save('acceptance-result.json', dict(id=last_request, result=execute(command)))
        except Exception:
            save('acceptance-result.json', dict(id=last_request, error=traceback.format_exc()))
finally:
    if active:
        active['raw'].close()
    node.destroy_node()
    rclpy.shutdown()
