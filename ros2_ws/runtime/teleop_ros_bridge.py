"""Pure teleoperation ROS bridge (runs in the .venvs/ros2 / Python 3.10 environment).

Receives SO-101 leader joint angles over ZMQ PULL (from teleop_leader.py, Python 3.12)
and republishes them as ROS topics consumed by lekiwi_bridge:

  - /arm/joint_commands (sensor_msgs/JointState, radians) for the 5 rotational joints
  - /lekiwi/gripper/command (std_msgs/Float64, 0..100) for the gripper

This process deliberately does NOT import lerobot: leader-arm reading lives in the
Python 3.12 environment. ZMQ is the neutral bridge.

Usage:
    source /opt/ros/humble/setup.bash
    source /path/to/ros2_ws/install/setup.bash
    source /path/to/.venvs/ros2/bin/activate
    python teleop_ros_bridge.py --port 5590
"""

import argparse
import json
import math
import time

import rclpy
import zmq
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64

# Leader joint names -> ROS joint names. The leader has no "arm_" prefix; the ROS
# /arm/joint_commands topic uses the bare names expected by core.JOINTS.
JOINT_ORDER = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll"]


class TeleopRosBridge(Node):
    def __init__(self, port):
        super().__init__("teleop_ros_bridge")
        self.port = port
        self.joint_pub = self.create_publisher(JointState, "/arm/joint_commands", 10)
        self.gripper_pub = self.create_publisher(Float64, "/lekiwi/gripper/command", 10)

        self.ctx = zmq.Context()
        self.sock = self.ctx.socket(zmq.PULL)
        self.sock.setsockopt(zmq.LINGER, 0)
        self.sock.setsockopt(zmq.RCVTIMEO, 100)  # 100 ms poll, lets the node stay responsive
        self.sock.connect(f"tcp://127.0.0.1:{port}")

        # Publish at ~30 Hz via a timer; each tick drains the latest leader reading.
        self.timer = self.create_timer(1.0 / 30.0, self._tick)
        self._latest = None
        self.get_logger().info(f"Teleop ROS bridge listening on port {port}")

    def _tick(self):
        # Drain all pending messages; keep the newest.
        latest = None
        while True:
            try:
                raw = self.sock.recv(zmq.NOBLOCK)
            except zmq.Again:
                break
            try:
                latest = json.loads(raw.decode("utf-8"))
            except (ValueError, UnicodeError):
                continue
        if latest is None:
            return

        # Publish the 5 rotational joints in radians.
        joint = JointState()
        joint.header.stamp = self.get_clock().now().to_msg()
        joint.name = list(JOINT_ORDER)
        joint.position = []
        for name in JOINT_ORDER:
            key = f"{name}.pos"
            if key not in latest:
                # Missing a joint this cycle; skip publishing a partial/invalid command.
                return
            joint.position.append(math.radians(float(latest[key])))
        self.joint_pub.publish(joint)

        # Publish the gripper (0..100) as a separate Float64.
        grip_key = "gripper.pos"
        if grip_key in latest:
            g = Float64()
            g.data = float(max(0.0, min(100.0, latest[grip_key])))
            self.gripper_pub.publish(g)

    def destroy_node(self):
        self.sock.close()
        self.ctx.term()
        super().destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=5590, help="ZMQ PULL port (must match teleop_leader.py)")
    args = parser.parse_args()

    rclpy.init()
    node = TeleopRosBridge(args.port)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
