"""Test-only ROS publishers/subscribers and fixtures. No Zenoh client or data bridge."""
import argparse
import hashlib
import json
import os
import re
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from ftservo_ros.msg import MotorCommand, MotorCommands
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import serialize_message, deserialize_message
from rclpy.utilities import get_rmw_implementation_identifier
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import String


def save(path, value):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(path.suffix + ".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2), encoding="utf-8")
    temporary.replace(path)


def schema_bundle(root):
    """Collect original .msg sources, including transitive dependencies, for test fixtures."""
    sources = {}
    primitive = {"bool", "byte", "char", "float32", "float64", "string", "wstring"}
    primitive.update(f"{sign}int{bits}" for sign in ("", "u") for bits in (8, 16, 32, 64))

    def visit(name):
        if name in sources:
            return
        package, message = name.split("/")
        source = Path(get_package_share_directory(package), "msg", message + ".msg").read_text(encoding="utf-8")
        sources[name] = source
        for line in source.splitlines():
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            field_type = re.split(r"\[|<=", line.split()[0], maxsplit=1)[0]
            if field_type in primitive:
                continue
            if "/" not in field_type:
                field_type = package + "/" + field_type
            visit(field_type.replace("/msg/", "/"))

    visit(root)
    # ROS full-text format: root is first, followed by named dependency definitions.
    chunks = [sources[root]]
    chunks.extend("=" * 80 + "\nMSG: " + name + "\n" + text for name, text in sources.items() if name != root)
    return {"type": root, "definition": "\n".join(chunks), "sources": sources}


def fixtures(output):
    output = Path(output)
    output.mkdir(parents=True, exist_ok=True)
    message = MotorCommands()
    message.header.stamp.sec = 12
    message.header.stamp.nanosec = 345678901
    message.header.frame_id = "spike_камера"
    message.commands = [
        MotorCommand(motor_id=1, target_position=0.37, target_velocity=0.0,
                     target_acceleration=0.0, ignore_limits=False),
        MotorCommand(motor_id=12, target_position=-0.125, target_velocity=1.5,
                     target_acceleration=2.75, ignore_limits=True),
    ]
    (output / "motor.cdr").write_bytes(serialize_message(message))
    save(output / "motor.expected.json", message_to_ordereddict(message))
    save(output / "motor.schema.json", schema_bundle("ftservo_ros/MotorCommands"))
    save(output / "strings.json", ["" if i == 0 else f"Сообщение №{i:03d} · Панда 🐼" for i in range(100)])
    save(output / "ros-environment.json", {"ros_distro": os.environ["ROS_DISTRO"],
         "rmw": get_rmw_implementation_identifier(), "domain": os.environ.get("ROS_DOMAIN_ID")})


def exchange(args):
    values = json.loads(Path(args.series).read_text(encoding="utf-8"))
    rclpy.init()
    node = rclpy.create_node("spike_" + args.mode)
    received = []
    qos = QoSProfile(depth=1024, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL if args.mode == "retain" else DurabilityPolicy.VOLATILE)
    try:
        if args.mode == "receive":
            node.create_subscription(String, args.topic, lambda msg: received.append(msg.data), qos)
            save(args.ready, {"ready": True, "topic": args.topic})
            until = time.monotonic() + args.timeout
            while len(received) < len(values) and time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=0.02)
            save(args.output, {"received": received, "expected": values, "pass": received == values})
            if received != values:
                raise RuntimeError(f"Expected {len(values)} messages, received {len(received)}")
        else:
            if args.mode == "retain":
                qos.depth = 1
            publisher = node.create_publisher(String, args.topic, qos)
            until = time.monotonic() + 15
            # Retained data is deliberately emitted before any browser subscription.
            while args.mode == "publish" and publisher.get_subscription_count() == 0 and time.monotonic() < until:
                rclpy.spin_once(node, timeout_sec=0.1)
            if args.mode == "publish" and publisher.get_subscription_count() == 0:
                raise RuntimeError("No DDS subscription discovered")
            outgoing = values if args.mode == "publish" else ["Сохранённое значение · " + args.topic]
            for value in outgoing:
                publisher.publish(String(data=value))
                rclpy.spin_once(node, timeout_sec=0.025)
            save(args.output, {"published": outgoing, "count": len(outgoing), "topic": args.topic})
            if args.mode == "retain":
                until = time.monotonic() + args.timeout
                while time.monotonic() < until:
                    rclpy.spin_once(node, timeout_sec=0.1)
            else:
                for _ in range(20):
                    rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        node.destroy_node()
        rclpy.shutdown()


def demo(args):
    """Visible demo: ordinary ROS messages, with a separate diagnostic snapshot."""
    rclpy.init()
    node = rclpy.create_node("spike_live_demo")
    qos = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)
    prefix = args.topic.rstrip("/")
    string_pub = node.create_publisher(String, prefix + "/from_ros", qos)
    motor_pub = node.create_publisher(MotorCommands, prefix + "/motor_commands", qos)
    ack_pub = node.create_publisher(String, prefix + "/ack", qos)
    snapshot = {"sent": [], "received": [], "rawReceived": [], "topics": {
        "fromRos": prefix + "/from_ros", "motor": prefix + "/motor_commands",
        "fromBrowser": prefix + "/from_browser", "ack": prefix + "/ack"}}
    seq = 0

    def receive(message):
        payload = serialize_message(message)
        snapshot["received"].append({"at": time.time(), "data": message.data,
                                     "cdrHex": payload.hex(" "), "sha256": hashlib.sha256(payload).hexdigest()})
        snapshot["received"] = snapshot["received"][-20:]
        print("ROS RECEIVED " + message.data, flush=True)
        ack_pub.publish(String(data=message.data))
        save(args.output, snapshot)

    node.create_subscription(String, prefix + "/from_browser", receive, qos)

    def observe_raw(payload, message_type, direction):
        message = deserialize_message(payload, message_type)
        raw = {"cdrHex": payload.hex(" "), "sha256": hashlib.sha256(payload).hexdigest(), "bytes": len(payload)}
        if direction == "return":
            snapshot["rawReceived"].append({"data": message.data, **raw})
            snapshot["rawReceived"] = snapshot["rawReceived"][-20:]
        else:
            entry = next((entry for entry in reversed(snapshot["sent"])
                          if (entry["data"] == message.data if direction == "string"
                              else entry["motor"]["header"]["stamp"] == message_to_ordereddict(message.header.stamp))), None)
            if entry is not None:
                entry[direction + "Dds"] = raw
        save(args.output, snapshot)

    node.create_subscription(String, prefix + "/from_ros", lambda raw: observe_raw(raw, String, "string"), qos, raw=True)
    node.create_subscription(MotorCommands, prefix + "/motor_commands", lambda raw: observe_raw(raw, MotorCommands, "motor"), qos, raw=True)
    node.create_subscription(String, prefix + "/from_browser", lambda raw: observe_raw(raw, String, "return"), qos, raw=True)

    def publish():
        nonlocal seq
        seq += 1
        text = f"ROS → браузер · сообщение №{seq:03d} · Панда 🐼"
        string = String(data=text)
        motor = MotorCommands()
        motor.header.stamp = node.get_clock().now().to_msg()
        motor.header.frame_id = "demo"
        motor.commands = [MotorCommand(motor_id=1, target_position=0.37, target_velocity=0.0,
                                       target_acceleration=0.0, ignore_limits=False)]
        string_bytes, motor_bytes = serialize_message(string), serialize_message(motor)
        entry = {"seq": seq, "at": time.time(), "data": text,
                 "stringCdrHex": string_bytes.hex(" "), "stringSha256": hashlib.sha256(string_bytes).hexdigest(),
                 "motor": message_to_ordereddict(motor), "motorCdrHex": motor_bytes.hex(" "),
                 "motorSha256": hashlib.sha256(motor_bytes).hexdigest()}
        snapshot["sent"].append(entry)
        snapshot["sent"] = snapshot["sent"][-20:]
        string_pub.publish(string)
        motor_pub.publish(motor)
        print("ROS SENT " + text + " | motor_id=1 target_position=0.37", flush=True)
        save(args.output, snapshot)

    node.create_timer(3.0, publish)
    save(args.output, snapshot)
    try:
        until = time.monotonic() + args.timeout
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["fixtures", "publish", "receive", "retain", "demo"])
    parser.add_argument("--output", required=True)
    parser.add_argument("--series", default="/results/strings.json")
    parser.add_argument("--topic")
    parser.add_argument("--ready", default="/results/receiver-ready.json")
    parser.add_argument("--timeout", type=float, default=45)
    args = parser.parse_args()
    if args.mode == "fixtures":
        fixtures(args.output)
    elif args.mode == "demo":
        demo(args)
    else:
        exchange(args)
