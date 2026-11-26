"""Bridge ROS 2 MotorCommands and measured browser JointState samples over Zenoh."""
import argparse
import json
import math
import re
import threading
from contextlib import ExitStack
from queue import Empty, SimpleQueue

import rclpy
import zenoh
from builtin_interfaces.msg import Time
from ftservo_ros.msg import MotorCommands
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rosidl_runtime_py.convert import message_to_ordereddict
from sensor_msgs.msg import CompressedImage, JointState

JOINTS = {f"{part}_{leg}_joint" for leg in ("fl", "fr", "bl", "br")
          for part in ("leg_block", "hip", "shin")}


def finite_number(value):
    return type(value) in (float, int) and math.isfinite(value)


def simulation_stamp(seconds):
    if not finite_number(seconds) or not 0 <= seconds < 2**31:
        raise ValueError("invalid simulation time")
    sec, nanosec = divmod(round(seconds * 1_000_000_000), 1_000_000_000)
    if sec >= 2**31:
        raise ValueError("simulation time out of ROS range")
    return Time(sec=sec, nanosec=nanosec)


def decode_joint_state(payload):
    if len(payload) > 16384:
        raise ValueError("joint state exceeds 16 KiB")
    sample = json.loads(payload)
    if not isinstance(sample, dict):
        raise ValueError("expected a joint state object")
    names = sample.get("name")
    if not isinstance(names, list) or len(names) != len(JOINTS) or set(names) != JOINTS:
        raise ValueError("expected the 12 model joint names")
    for key in ("position", "velocity"):
        values = sample.get(key)
        if not isinstance(values, list) or len(values) != len(names) or not all(map(finite_number, values)):
            raise ValueError(f"invalid {key}")
    state = JointState()
    state.header.stamp = simulation_stamp(sample.get("time"))
    state.name = names
    state.position = list(map(float, sample["position"]))
    state.velocity = list(map(float, sample["velocity"]))
    return state


class WebBridge(Node):
    def __init__(self, session, name, owner):
        super().__init__("web_bridge", namespace=f"/sim/{name}")
        self.prefix = f"rds2p/sim/{name}/{owner}"
        self.session = session
        self.states = self.create_publisher(JointState, "joint_states", 10)
        self.images = self.create_publisher(CompressedImage, "camera/image_raw/compressed", 1)
        self.create_subscription(MotorCommands, "motors/commands", self.forward, 10)
        self.lock = threading.Lock()
        self.latest = None
        self.latest_image = None
        self.ready = self.create_guard_condition(self.publish_latest)

    def forward(self, message):
        try:
            if not 1 <= len(message.commands) <= 12:
                raise ValueError("expected 1–12 motors")
            payload = json.dumps(message_to_ordereddict(message), allow_nan=False)
            if len(payload.encode()) > 16384:
                raise ValueError("MotorCommands exceeds 16 KiB")
            self.session.put(self.prefix + "/motors/commands", payload, encoding=zenoh.Encoding.APPLICATION_JSON)
        except (ValueError, zenoh.ZError) as error:
            self.get_logger().warning(f"MotorCommands could not be forwarded: {error}")

    def receive_state(self, sample):
        try:
            state = decode_joint_state(sample.payload.to_bytes())
        except (ValueError, TypeError, OverflowError, RecursionError) as error:
            self.get_logger().warning(f"Invalid browser joint state: {error}")
            return
        # SDK callbacks run on Zenoh threads. Keep at most one sample for the ROS executor.
        with self.lock:
            self.latest = state
        self.ready.trigger()

    def publish_latest(self):
        with self.lock:
            state, self.latest = self.latest, None
            image, self.latest_image = self.latest_image, None
        if state is not None:
            self.states.publish(state)
        if image is not None:
            self.images.publish(image)

    def receive_image(self, sample):
        try:
            jpeg = sample.payload.to_bytes()
            if len(jpeg) > 2**20 or not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
                raise ValueError("invalid JPEG")
            if sample.attachment is None:
                raise ValueError("missing frame time")
            image = CompressedImage()
            image.header.stamp = simulation_stamp(float(sample.attachment.to_bytes()))
            image.header.frame_id = "camera"
            image.format = "jpeg"
            image.data = jpeg
        except (ValueError, TypeError, OverflowError) as error:
            self.get_logger().warning(f"Invalid browser camera frame: {error}")
            return
        with self.lock:
            self.latest_image = image
        self.ready.trigger()


def serve(session):
    # Serialize ownership changes and ROS graph mutations on the executor thread.
    executor = SingleThreadedExecutor()
    manager = Node("rds2p_web_sessions")
    executor.add_node(manager)
    events = SimpleQueue()
    clients = {}
    routes = {}

    def reconcile():
        while True:
            try:
                name, owner, present = events.get_nowait()
            except Empty:
                return
            waiting = clients.setdefault(name, [])
            previous = waiting[0] if waiting else None
            if present and owner not in waiting:
                waiting.append(owner)
            elif not present and owner in waiting:
                waiting.remove(owner)
            current = waiting[0] if waiting else None
            if not waiting:
                del clients[name]
            if previous == current:
                continue
            if name in routes:
                routes.pop(name).close()
            if current:
                with ExitStack() as stack:
                    node = WebBridge(session, name, current)
                    stack.callback(node.destroy_node)
                    executor.add_node(node)
                    stack.callback(executor.remove_node, node)
                    stack.enter_context(session.declare_subscriber(node.prefix + "/joint_states", node.receive_state))
                    stack.enter_context(session.declare_subscriber(node.prefix + "/camera/jpeg", node.receive_image))
                    stack.enter_context(session.liveliness().declare_token(node.prefix + "/ready"))
                    routes[name] = stack.pop_all()

    guard = manager.create_guard_condition(reconcile)

    def presence(sample):
        match = re.fullmatch(r"rds2p/clients/([a-z][a-z0-9_]{0,31})/([0-9a-f]{32})", str(sample.key_expr))
        if match:
            events.put((*match.groups(), sample.kind == zenoh.SampleKind.PUT))
            guard.trigger()

    try:
        with session.liveliness().declare_subscriber("rds2p/clients/*/*", presence, history=True):
            manager.get_logger().info("Waiting for browser simulations")
            executor.spin()
    finally:
        for route in routes.values():
            route.close()
        manager.destroy_node()
        executor.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--endpoint", default="tcp/127.0.0.1:7447")
    args, ros_args = parser.parse_known_args()
    config = zenoh.Config()
    config.insert_json5("mode", '"client"')
    config.insert_json5("connect/endpoints", json.dumps([args.endpoint]))
    rclpy.init(args=ros_args)
    try:
        with zenoh.open(config) as session:
            serve(session)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
