"""ROS graph adapter. Never imports LeRobot or opens a serial device."""

import json
import math
import time

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist, TwistStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool, Trigger

from .core import Controller, JOINTS, POSITION_KEYS, ZERO_BASE, finite, parse_header
from .freshness import source_time
from .transport import Transport
from .tasks import TaskManager


NANOSECONDS = 1_000_000_000


def _observation_end_times(meta, names, received_at):
    """Validate timing supplied by the host on the shared boot's monotonic clock."""
    if "timing" not in meta:
        return None
    timing = meta["timing"]
    if (
        not isinstance(timing, dict)
        or set(timing) != {"version", "clock_domain", "clock_kind", "arm", "cameras"}
        or type(timing["version"]) is not int
        or timing["version"] != 1
        or timing["clock_domain"] != meta["clock"]
        or timing["clock_kind"] not in ("linux_boot_id", "unverified")
        or not isinstance(timing["cameras"], dict)
        or set(timing["cameras"]) != set(names)
    ):
        raise ValueError("Invalid observation timing metadata")

    def interval(data, prefix):
        start_key, end_key = prefix + "_start_s", prefix + "_end_s"
        if not isinstance(data, dict) or set(data) != {start_key, end_key}:
            raise ValueError("Missing observation acquisition interval")
        start, end = finite(data[start_key]), finite(data[end_key])
        if not 0 <= start <= end <= received_at:
            raise ValueError("Invalid observation acquisition interval")
        return start, end

    arm_start, arm_end = interval(timing.get("arm"), "read")
    cameras = {name: interval(timing["cameras"][name], "retrieve") for name in names}
    if meta["sampled_at"] != min([arm_start, *(start for start, _ in cameras.values())]):
        raise ValueError("Observation source timestamp differs from its earliest acquisition")
    return arm_end, {name: end for name, (_, end) in cameras.items()}


def _observation_source_intervals(meta, previous):
    """A new oldest-source watermark must not hide another source moving backwards."""
    timing = meta.get("timing")
    if timing is None:
        return None
    sources = {"arm": (timing["arm"]["read_start_s"], timing["arm"]["read_end_s"])}
    sources.update({
        name: (interval["retrieve_start_s"], interval["retrieve_end_s"])
        for name, interval in timing["cameras"].items()
    })
    if previous is not None and (
        set(previous) != set(sources)
        or any(bound < prior for name, bounds in sources.items()
               for bound, prior in zip(bounds, previous[name]))
    ):
        raise ValueError("Observation source interval moved backwards")
    return sources


class BridgeNode(Node):
    def __init__(self, **kwargs):
        super().__init__("lekiwi_bridge", **kwargs)
        defaults = dict(
            host="127.0.0.1",
            command_port=5555,
            observation_port=5556,
            record_command_port=5565,
            record_observation_port=5566,
            policy_command_port=5575,
            policy_observation_port=5576,
            frequency=60.0,
            command_timeout=0.3,
            observation_timeout=0.5,
            max_linear=0.3,
            max_angular_deg=90.0,
            expected_cameras=["front", "wrist"],
            allow_legacy_unstamped_commands=False,
            task_config="/home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/config/runtime.json",
            allow_tasks=False,
            task_python="/home/liyong/miniconda3/envs/lekiwi_act/bin/python",
            task_runner="/home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/runtime/task_runner.py",
            task_log_dir="/home/liyong/Projects/lekiwi-ros2-humble/logs/tasks",
        )
        values = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        self.controller = Controller(
            **{
                k: values[k]
                for k in ("command_timeout", "observation_timeout", "max_linear", "max_angular_deg")
            }
        )
        if values["frequency"] <= 0 or not math.isfinite(values["frequency"]):
            raise ValueError("frequency must be finite and positive")
        self.transport = Transport(
            **{
                k: values[k]
                for k in (
                    "host",
                    "command_port",
                    "observation_port",
                    "record_command_port",
                    "record_observation_port",
                    "policy_command_port",
                    "policy_observation_port",
                )
            }
        )
        self.expected_cameras = set(values["expected_cameras"])
        self.observation_stamp_source = None
        self._observation_sources = None
        self.tasks = TaskManager(
            values["task_python"],
            values["task_runner"],
            values["task_config"],
            values["task_log_dir"],
            (values["record_command_port"], values["record_observation_port"]),
            (values["policy_command_port"], values["policy_observation_port"]),
        )
        self.task_config, self.allow_tasks = values["task_config"], values["allow_tasks"]
        self.joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self.gripper_pub = self.create_publisher(Float64, "/lekiwi/gripper/state", 10)
        self.velocity_pub = self.create_publisher(TwistStamped, "/lekiwi/base_velocity", 10)
        self.status_pub = self.create_publisher(String, "/lekiwi/status", 10)
        self.image_pubs = {
            name: self.create_publisher(Image, f"/camera/{name}/image_raw", qos_profile_sensor_data)
            for name in ("front", "wrist")
        }
        self.create_subscription(
            Twist,
            "/cmd_vel",
            lambda m: self._legacy_command(self.controller.twist, m.linear.x, m.linear.y, m.angular.z),
            1,
        )
        self.create_subscription(TwistStamped, "/cmd_vel_stamped", self._stamped_twist, 1)
        self.create_subscription(JointState, "/arm/joint_commands", self._joint_command, 1)
        self.create_subscription(
            Float64,
            "/lekiwi/gripper/command",
            lambda m: self._legacy_command(self.controller.gripper, m.data),
            1,
        )
        self.create_subscription(JointState, "/lekiwi/gripper/command_stamped", self._stamped_gripper, 1)
        self.create_service(SetBool, "/lekiwi/estop", self._estop)
        for mode, label in [("record", "recording"), ("policy", "policy")]:
            self.create_service(
                Trigger, "/lekiwi/start_" + label, lambda req, res, name=mode: self._start_task(name, res)
            )
            self.create_service(
                Trigger, "/lekiwi/stop_" + label, lambda req, res, name=mode: self._stop_task(name, res)
            )
        for mode in ("ros", "record", "policy"):
            self.create_service(
                Trigger, "/lekiwi/use_" + mode, lambda req, res, name=mode: self._select(name, res)
            )
        self.timer = self.create_timer(1.0 / values["frequency"], self._tick)
        self.status_timer = self.create_timer(1.0, self._status)
        self.closed = False
        self.get_logger().info("Bridge ready; waiting for fresh host observations and explicit commands.")

    def _command(self, method, *args):
        try:
            method(*args)
        except ValueError as exc:
            self.get_logger().warning(str(exc), throttle_duration_sec=2.0)

    def _legacy_command(self, method, *args):
        if self.get_parameter("allow_legacy_unstamped_commands").value is not True:
            self.get_logger().warning(
                "Rejected unstamped ROS command. Use a stamped topic or enable allow_legacy_unstamped_commands.",
                throttle_duration_sec=2.0,
            )
            return
        self._command(method, *args, time.monotonic())

    def _stamped_command(self, message, method, *args):
        # Convert producer wall time conservatively into the controller's monotonic lease.
        now = time.monotonic()
        stamp = getattr(getattr(message, "header", None), "stamp", None)
        sec, nanosec = getattr(stamp, "sec", None), getattr(stamp, "nanosec", None)
        if (
            type(sec) is not int
            or type(nanosec) is not int
            or not 0 <= sec <= 2**31 - 1
            or not 0 <= nanosec < NANOSECONDS
            or (sec == 0 and nanosec == 0)
        ):
            raise ValueError("ROS command requires a valid, nonzero system-time stamp")
        age = (time.time_ns() - (sec * NANOSECONDS + nanosec)) / NANOSECONDS
        if not 0 <= age < self.controller.command_timeout:
            raise ValueError("ROS command stamp is stale or in the future")
        method(*args, now, sampled_at=now - age)

    def _stamped_twist(self, message):
        if getattr(getattr(message, "header", None), "frame_id", "") not in ("", "base_link"):
            self.get_logger().warning(
                "TwistStamped commands require an empty frame_id or base_link", throttle_duration_sec=2.0
            )
            return
        twist = message.twist
        self._command(
            self._stamped_command, message, self.controller.twist, twist.linear.x, twist.linear.y, twist.angular.z
        )

    def _joint_command(self, message):
        self._command(self._stamped_command, message, self.controller.arm, message.name, message.position)

    def _stamped_gripper(self, message):
        if list(message.name) != ["gripper"] or len(message.position) != 1:
            self.get_logger().warning(
                "Stamped gripper commands require one gripper position", throttle_duration_sec=2.0
            )
            return
        self._command(self._stamped_command, message, self.controller.gripper, message.position[0])

    def _send_stop(self):
        if self.transport.send_action(ZERO_BASE, **self.controller.packet_timing()):
            self.controller.stop_sent()

    def _select(self, mode, response):
        try:
            self.controller.select(mode, time.monotonic())
            self._send_stop()
            if self.tasks is not None:
                self.tasks.stop()
            self.transport.flush_commands()
            response.success, response.message = True, "Control mode: " + mode
        except ValueError as exc:
            response.success, response.message = False, str(exc)
        return response

    def _estop(self, request, response):
        self.controller.estop(request.data, time.monotonic())
        self._send_stop()
        if self.tasks is not None:
            self.tasks.stop()
        self.transport.flush_commands()
        response.success = True
        response.message = (
            "Emergency stop latched" if request.data else "Released; ROS mode, waiting for new commands"
        )
        return response

    def _start_task(self, mode, response):
        try:
            if not self.allow_tasks:
                raise ValueError(
                    "Task execution is disabled; enable allow_tasks only after configuring real hardware/model"
                )
            now = time.monotonic()
            if (
                self.controller.stopped
                or now - self.controller.observed_at > self.controller.observation_timeout
            ):
                raise ValueError("Release emergency stop and establish a fresh host connection first")
            # TaskManager can reject the request (e.g. a worker already
            # owns the stream). Leave control untouched until it accepts.
            self.tasks.start(mode)
            self.transport.flush_commands()
            self.controller.select(mode, now)
            self._send_stop()
            response.success, response.message = (
                True,
                "Task process started; monitor /lekiwi/status and " + str(self.tasks.log_path),
            )
        except ValueError as exc:
            response.success, response.message = False, str(exc)
        return response

    def _stop_task(self, mode, response):
        if self.controller.mode != mode:
            response.success, response.message = False, "Requested task is not the active control source"
            return response
        return self._select("ros", response)

    def _publish_observation(self, state, images, received_ns, arm_ns, camera_ns):
        msg = JointState()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(arm_ns, NANOSECONDS)
        msg.name = list(JOINTS)
        msg.position = [math.radians(state[key]) for key in POSITION_KEYS[:5]]
        self.joint_pub.publish(msg)
        grip = Float64()
        grip.data = state["arm_gripper.pos"]
        self.gripper_pub.publish(grip)
        velocity = TwistStamped()
        velocity.header.stamp.sec, velocity.header.stamp.nanosec = divmod(received_ns, NANOSECONDS)
        velocity.header.frame_id = "base_link"
        velocity.twist.linear.x, velocity.twist.linear.y = state["x.vel"], state["y.vel"]
        velocity.twist.angular.z = math.radians(state["theta.vel"])
        self.velocity_pub.publish(velocity)
        for name, image in images.items():
            msg = Image()
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(camera_ns.get(name, received_ns), NANOSECONDS)
            msg.header.frame_id = name + "_camera_optical_frame"
            msg.height, msg.width = image.shape[:2]
            # Upstream host JPEG-encodes RGB arrays with OpenCV; imdecode restores those RGB array values.
            # Match the official LeKiwiClient exactly; do not apply another channel swap.
            msg.encoding, msg.is_bigendian, msg.step = "rgb8", False, image.shape[1] * 3
            msg.data = image.tobytes()
            self.image_pubs[name].publish(msg)

    def _tick(self):
        frames = self.transport.receive_observation()
        if frames:
            received_at, received_ns = time.monotonic(), time.time_ns()
            try:
                if len(frames[0]) > 16384:
                    raise ValueError("Observation header too large")
                packet = json.loads(frames[0])
                sampled_at = source_time(packet, self.controller.observation_timeout, received_at)
                state, names = parse_header(frames)
                if set(names) != self.expected_cameras:
                    raise ValueError("Host camera list differs from expected_cameras")
                end_times = _observation_end_times(packet["_lekiwi"], names, received_at)
                sources = _observation_source_intervals(packet["_lekiwi"], self._observation_sources)
                images = {}
                for name, jpeg in zip(names, frames[1:]):
                    if not jpeg or len(jpeg) > 8_000_000:
                        raise ValueError("Invalid JPEG size")
                    image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
                    if image is None or max(image.shape[:2]) > 4096:
                        raise ValueError("Invalid JPEG image")
                    images[name] = image
                source_time(packet, self.controller.observation_timeout)
                if sampled_at > self.controller.observed_at:
                    arm_ns, camera_ns = received_ns, {}
                    stamp_source = "bridge_receive_time"
                    if end_times is not None:
                        arm_end, camera_ends = end_times
                        arm_ns = received_ns - round((received_at - arm_end) * NANOSECONDS)
                        camera_ns = {
                            name: received_ns - round((received_at - end) * NANOSECONDS)
                            for name, end in camera_ends.items()
                        }
                        stamp_source = "software_acquisition_end"
                    self.controller.observe(state, sampled_at)
                    self._observation_sources = sources
                    self._publish_observation(state, images, received_ns, arm_ns, camera_ns)
                    self.observation_stamp_source = stamp_source
                    self.transport.relay_observation(self.controller.mode, frames)
            except (UnicodeError, ValueError, OverflowError, cv2.error) as exc:
                self.get_logger().warning("Rejected observation: " + str(exc), throttle_duration_sec=2.0)
        for source, command, sampled_at, expires_at, retire_before in self.transport.external_commands():
            self.controller.external(
                source, command, time.monotonic(), sampled_at=sampled_at, expires_at=expires_at,
                retire_before=retire_before,
            )
        now = time.monotonic()
        if self.tasks is not None:
            retired_mode = self.tasks.mode
            if self.tasks.finished() and self.controller.mode == retired_mode and not self.controller.stopped:
                self.transport.flush_commands()
                self.controller.select("ros", now)
        action = self.controller.action(now)
        if action == ZERO_BASE:
            self._send_stop()
        elif action is not None:
            self.transport.send_action(action, **self.controller.packet_timing())

    def _status(self):
        msg = String()
        age = time.monotonic() - self.controller.observed_at
        msg.data = json.dumps(
            dict(
                mode=self.controller.mode,
                estop=self.controller.stopped,
                host_age_s=round(age, 3) if math.isfinite(age) else None,
                host_connected=age <= self.controller.observation_timeout,
                allow_legacy_unstamped_commands=self.get_parameter("allow_legacy_unstamped_commands").value is True,
                observation_stamp_source=self.observation_stamp_source,
                base_velocity_stamp_source="bridge_receive_time",
                task=self.tasks.status() if self.tasks else None,
            )
        )
        self.status_pub.publish(msg)

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.timer.cancel()
        self.status_timer.cancel()
        self.controller.estop(True, time.monotonic())
        self._send_stop()
        if self.tasks is not None:
            self.tasks.stop()
        self.transport.close()
        if self.tasks is not None:
            self.tasks.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = BridgeNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
