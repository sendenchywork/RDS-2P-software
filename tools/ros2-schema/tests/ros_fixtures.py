"""Independent rclpy serialization/deserialization oracle, never a transport component."""
from array import array
import json
import math
from pathlib import Path
import sys

from rclpy.serialization import serialize_message, deserialize_message
from rclpy.utilities import get_rmw_implementation_identifier
from rosidl_runtime_py.utilities import get_message
from builtin_interfaces.msg import Time
from std_msgs.msg import String, Header
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, JointState, CompressedImage
from ftservo_ros.msg import MotorCommand, MotorCommands
from schema_test.msg import Bounds, Empty
from schema_middle.msg import Middle
from schema_leaf.msg import Leaf

TYPE_FIELDS = {}

def oracle(value, field_type=''):
    if hasattr(value, 'get_fields_and_field_types'):
        return {name: oracle(getattr(value, name), kind) for name, kind in value.get_fields_and_field_types().items()}
    if isinstance(value, bytes) and len(value) == 1 and field_type in ('octet', 'byte'):
        return value[0]
    if getattr(value, 'ndim', None) == 0:
        value = value.item()
    if isinstance(value, (list, tuple, array, bytes, bytearray)) or hasattr(value, 'tolist'):
        return [item[0] if isinstance(item, bytes) and len(item) == 1 else oracle(item, field_type) for item in value]
    if isinstance(value, bool):
        return value
    if 'int64' in field_type:
        return {'$bigint': str(value)}
    if isinstance(value, float) and not math.isfinite(value):
        return {'$float': 'nan' if math.isnan(value) else 'inf' if value > 0 else '-inf'}
    if hasattr(value, 'item'):
        return value.item()
    return value


def fixtures():
    stamp = Time(sec=2147483647, nanosec=999999999)
    header = Header(stamp=stamp, frame_id='Панда/камера 🐼')
    command = MotorCommand(motor_id=12, target_position=-0.125, target_velocity=1.5, target_acceleration=2.75, ignore_limits=True)
    motors = MotorCommands(header=header, commands=[MotorCommand(motor_id=1, target_position=0.37), command])
    twist = Twist()
    twist.linear.x, twist.linear.y, twist.linear.z = 0.1, -0.2, 123.4567890123
    twist.angular.x, twist.angular.y, twist.angular.z = -1.5, 2.75, -0.000123456789
    imu = Imu(header=header)
    imu.orientation.x, imu.orientation.y, imu.orientation.z, imu.orientation.w = 0.1, -0.2, 0.3, 0.9
    imu.angular_velocity.x, imu.linear_acceleration.z = -0.125, 9.81
    imu.orientation_covariance = [float(i) / 10 for i in range(9)]
    imu.angular_velocity_covariance = [float(-i) / 20 for i in range(9)]
    imu.linear_acceleration_covariance = [0.0] * 9
    joint = JointState(header=header, name=['левая_нога', 'правая_нога'], position=[0.37, -0.125], velocity=[1.5, -2.75], effort=[])
    image = CompressedImage(header=header, format='jpeg', data=[0, 1, 127, 128, 254, 255])
    nested = Middle(leaf=Leaf(label='глубина 🐼', token=18446744073709551615), coordinates=[-2147483648, 0, 2147483647])
    low = Bounds(nested=nested, enabled=True, i8=-128, u8=255, i16=-32768, u16=65535,
                 i32=-2147483648, u32=4294967295, i64=-9223372036854775808, u64=18446744073709551615,
                 f32=-1.234567, f64=1.23456789012345, label='панда',
                 values=[0, 9007199254740993, 18446744073709551615], signed_values=[-9223372036854775808, -9007199254740993, 9223372036854775807],
                 fixed=[-0.125, 0.0, 3.141592653589793], data=[0, 127, 128, 255], flags=[True, False, True], labels=['', 'Привет 🐼', '\ufeffСохрани BOM'],
                 octet=b'\xff', code=255, octets=[b'\x00', b'\x80', b'\xff'], codes=[0, 128, 255],
                 signed_bytes=[-128, 127], signed_shorts=[-32768, 32767], unsigned_shorts=[0, 65535],
                 signed_ints=[-2147483648, 2147483647], unsigned_ints=[0, 4294967295], singles=[-1.25, 3.5], records=[nested])
    high = Bounds(i8=127, i16=32767, i32=2147483647, i64=9223372036854775807, u64=0, label='12345678',
                  values=[0, 1, 2, 3], fixed=[float('nan'), float('inf'), -float('inf')], singles=[float('nan'), float('inf'), -float('inf')])
    pairs = [('std_msgs/msg/String', String(data='ROS → браузер 🐼 / UTF-8')),
             ('geometry_msgs/msg/Twist', twist), ('sensor_msgs/msg/Imu', imu),
             ('std_msgs/msg/Header', header), ('builtin_interfaces/msg/Time', stamp),
             ('ftservo_ros/msg/MotorCommand', command), ('ftservo_ros/msg/MotorCommands', motors),
             ('sensor_msgs/msg/JointState', joint), ('sensor_msgs/msg/CompressedImage', image),
             ('schema_test/msg/Bounds', low), ('schema_test/msg/Bounds', high), ('schema_test/msg/Empty', Empty()),
             ('std_msgs/msg/String', String(data='\ufeffBOM 🐼')),
             ('schema_test/msg/Bounds', Bounds(label='🐼' * 8))]
    # Zero-valued/empty variants exercise all ordinary types, negative time and array branches.
    for name, cls in [('std_msgs/msg/String', String), ('geometry_msgs/msg/Twist', Twist), ('sensor_msgs/msg/Imu', Imu),
                      ('std_msgs/msg/Header', Header), ('builtin_interfaces/msg/Time', Time),
                      ('ftservo_ros/msg/MotorCommand', MotorCommand), ('ftservo_ros/msg/MotorCommands', MotorCommands),
                      ('sensor_msgs/msg/JointState', JointState), ('sensor_msgs/msg/CompressedImage', CompressedImage)]:
        pairs.append((name, cls(sec=-2147483648, nanosec=0) if cls is Time else cls()))
    return [{'id': f'{i:02d}', 'type': name, 'message': value} for i, (name, value) in enumerate(pairs)]


def same(actual, expected, path='message', ros_type=''):
    if isinstance(expected, dict):
        if '$float' in expected:
            assert actual == expected, (path, actual, expected)
        else:
            assert actual.keys() == expected.keys(), path
            for key in expected:
                same(actual[key], expected[key], path + '.' + key, TYPE_FIELDS.get(ros_type, {}).get(key, ''))
    elif isinstance(expected, list):
        assert len(actual) == len(expected), path
        for index, value in enumerate(expected):
            same(actual[index], value, path + f'[{index}]', ros_type)
    elif isinstance(expected, float):
        tolerance = 1e-6 if ros_type == 'float32' else 1e-12
        assert abs(actual - expected) <= tolerance * max(1, abs(expected)), (path, actual, expected)
    else:
        assert actual == expected, (path, actual, expected)


mode, folder = sys.argv[1], Path(sys.argv[2])
TYPE_FIELDS = {definition['name']: {field['name']: field['type'] for field in definition['definitions']}
               for definition in json.loads((folder / 'source/schemas.json').read_text())['definitions']}
if mode == 'encode':
    encoded = []
    for fixture in fixtures():
        filename = fixture['id'] + '.cdr'
        raw = serialize_message(fixture['message'])
        assert raw[:4] == b'\x00\x01\x00\x00'
        (folder / filename).write_bytes(raw)
        encoded.append({'id': fixture['id'], 'type': fixture['type'], 'file': filename, 'expected': oracle(fixture['message'])})
    (folder / 'fixtures.json').write_text(json.dumps(encoded, ensure_ascii=False, indent=2))
    (folder / 'ros-environment.json').write_text(json.dumps({'distro': 'humble', 'rmw': get_rmw_implementation_identifier(),
        'python': sys.version, 'fixtures': len(encoded)}, indent=2))
else:
    results = []
    for fixture in json.loads((folder / 'fixtures.json').read_text()):
        received = deserialize_message((folder / ('browser-' + fixture['file'])).read_bytes(), get_message(fixture['type']))
        same(oracle(received), fixture['expected'], fixture['type'], fixture['type'])
        results.append({'id': fixture['id'], 'type': fixture['type'], 'status': 'PASS'})
    (folder / 'ros-decode.json').write_text(json.dumps(results, indent=2))
    print(json.dumps({'id': 'CDR-02', 'status': 'PASS', 'fixtures': len(results)}))
