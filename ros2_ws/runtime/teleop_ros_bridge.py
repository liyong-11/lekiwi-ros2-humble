"""Relay fresh mapped leader samples to ROS2 as one stamped JointState."""

import argparse
import json
import math
import time
from contextlib import ExitStack

from arm_mapping import ARM_POSITION_KEYS, LEADER_JOINTS, finite_float
from hardware_tools import DEFAULT_CONFIG, load_config


def decode_leader_sample(raw, *, now_ns, timeout_s):
    """Decode the complete, still-fresh source action and retain the original stamp."""
    try:
        packet = json.loads(raw)
        stamp = packet["source_time_ns"]
        if type(stamp) is not int or stamp <= 0 or not 0 <= now_ns - stamp < timeout_s * 1e9:
            return None
        action = packet["action"]
        values = [finite_float(action[key]) for key in ARM_POSITION_KEYS]
        if not 0 <= values[-1] <= 100:
            return None
        return stamp, [math.radians(value) for value in values[:-1]] + values[-1:]
    except (ValueError, TypeError, KeyError, OverflowError):
        return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=5590, help="Local ZMQ port")
    parser.add_argument("--config", default=DEFAULT_CONFIG, help="Path to runtime.json")
    args = parser.parse_args()
    cfg = load_config(args.config)
    rate = finite_float(cfg.get("control_hz", 60))
    timeout_s = finite_float(cfg.get("command_timeout_s", 0.3))
    if rate <= 0 or timeout_s <= 0:
        parser.error("control rate and command_timeout_s must be positive")

    import rclpy
    import zmq
    from rclpy.node import Node
    from sensor_msgs.msg import JointState

    with ExitStack() as stack:
        rclpy.init()
        stack.callback(lambda: rclpy.shutdown() if rclpy.ok() else None)
        node = Node("teleop_ros_bridge")
        stack.callback(node.destroy_node)
        publisher = node.create_publisher(JointState, "/arm/joint_commands", 1)
        ctx = zmq.Context()
        stack.callback(ctx.term)
        sock = ctx.socket(zmq.PULL)
        stack.callback(sock.close, linger=0)
        sock.setsockopt(zmq.CONFLATE, 1)
        sock.connect(f"tcp://127.0.0.1:{args.port}")
        last_stamp = 0

        def tick():
            nonlocal last_stamp
            try:
                raw = sock.recv(zmq.NOBLOCK)
            except zmq.Again:
                return
            decoded = decode_leader_sample(raw, now_ns=time.time_ns(), timeout_s=timeout_s)
            if decoded is None:
                return
            stamp, positions = decoded
            if stamp <= last_stamp:
                return
            command = JointState()
            command.header.stamp.sec, command.header.stamp.nanosec = divmod(stamp, 10**9)
            command.name = list(LEADER_JOINTS)
            command.position = positions
            publisher.publish(command)
            last_stamp = stamp

        node.create_timer(1.0 / rate, tick)
        node.get_logger().info(f"Teleop ROS bridge listening on port {args.port}")
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
