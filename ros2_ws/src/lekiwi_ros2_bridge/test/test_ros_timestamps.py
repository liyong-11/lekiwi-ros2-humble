"""Run production bridge callbacks and ownership logic on a fake ROS graph."""

import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from lekiwi_ros2_bridge import freshness
from lekiwi_ros2_bridge.core import POSITION_KEYS, ZERO_BASE
from lekiwi_ros2_bridge.freshness import CLOCK_ID, stamp


NOW_NS = 2_000_100_000_000
NOW_MONO = 100.1
STATE = dict.fromkeys(POSITION_KEYS, 10.0) | ZERO_BASE


def header(*, age_ns=0, frame_id=""):
    sec, nanosec = divmod(NOW_NS - age_ns, 1_000_000_000)
    return SimpleNamespace(stamp=SimpleNamespace(sec=sec, nanosec=nanosec), frame_id=frame_id)


def twist(*, age_ns=0, frame_id="", x=0.15):
    return SimpleNamespace(
        header=header(age_ns=age_ns, frame_id=frame_id),
        twist=SimpleNamespace(
            linear=SimpleNamespace(x=x, y=0.0),
            angular=SimpleNamespace(z=0.0),
        ),
    )


class Message:
    def __init__(self):
        self.header = header()
        self.twist = twist().twist


class Node:
    def __init__(self, _name):
        self.parameters = {}
        self.callbacks = {}
        self.messages = {}
        self.warnings = []

    def declare_parameter(self, name, default):
        self.parameters[name] = default
        return self.get_parameter(name)

    def get_parameter(self, name):
        return SimpleNamespace(value=self.parameters[name])

    def create_subscription(self, _msg_type, topic, callback, _qos):
        self.callbacks[topic] = callback

    def create_publisher(self, _msg_type, topic, _qos):
        self.messages[topic] = []
        return SimpleNamespace(publish=self.messages[topic].append)

    def create_service(self, *_):
        pass

    def create_timer(self, *_):
        pass

    def get_logger(self):
        return SimpleNamespace(info=lambda _: None, warning=lambda message, **_: self.warnings.append(message))


@pytest.fixture
def bridge(monkeypatch):
    ros_modules = {
        "rclpy": {},
        "rclpy.node": {"Node": Node},
        "rclpy.qos": {"qos_profile_sensor_data": object()},
        "geometry_msgs.msg": {"Twist": Message, "TwistStamped": Message},
        "sensor_msgs.msg": {"Image": Message, "JointState": Message},
        "std_msgs.msg": {"Float64": Message, "String": Message},
        "std_srvs.srv": {"SetBool": object(), "Trigger": object()},
    }
    for module, names in ros_modules.items():
        monkeypatch.setitem(sys.modules, module, SimpleNamespace(**names))
    source = Path(__file__).parents[1] / "lekiwi_ros2_bridge" / "bridge_node.py"
    spec = importlib.util.spec_from_file_location("lekiwi_ros2_bridge._test_bridge_node", source)
    adapter = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(adapter)
    monkeypatch.setattr(
        adapter, "time", SimpleNamespace(monotonic=lambda: NOW_MONO, time_ns=lambda: NOW_NS)
    )
    monkeypatch.setattr(freshness, "time", adapter.time)
    transport = SimpleNamespace(
        receive_observation=lambda: None,
        external_commands=lambda: [],
    )
    monkeypatch.setattr(adapter, "Transport", lambda **_: transport)
    monkeypatch.setattr(adapter, "TaskManager", lambda *_: None)
    bridge = adapter.BridgeNode()
    bridge.controller.observe(STATE, 100.0)
    return bridge


def test_stamped_twist_expires_from_source_stamp(bridge):
    callback = bridge.callbacks.get("/cmd_vel_stamped")
    assert callback is not None
    callback(twist(age_ns=200_000_000, frame_id="base_link"))
    assert bridge.controller.action(NOW_MONO)["x.vel"] == 0.15
    assert bridge.controller.packet_timing()["sampled_at"] == pytest.approx(99.9)
    assert bridge.controller.action(100.201) == ZERO_BASE


def test_stamped_gripper_expires_independently_of_new_base_command(bridge):
    target = SimpleNamespace(name=["gripper"], position=[27.0], header=header(age_ns=200_000_000))
    bridge.callbacks["/lekiwi/gripper/command_stamped"](target)
    bridge.callbacks["/cmd_vel_stamped"](twist())
    assert bridge.controller.action(NOW_MONO)["arm_gripper.pos"] == 27.0
    assert bridge.controller.action(100.201) == ZERO_BASE | {"x.vel": 0.15}


@pytest.mark.parametrize("topic", ["/cmd_vel_stamped", "/lekiwi/gripper/command_stamped", "/arm/joint_commands"])
@pytest.mark.parametrize("bad_header", [None, SimpleNamespace(), header(age_ns=NOW_NS),
                                        header(age_ns=300_000_000), header(age_ns=-1),
                                            SimpleNamespace(stamp=SimpleNamespace(sec=1999, nanosec=1_050_000_000)),
                                        SimpleNamespace(stamp=SimpleNamespace(sec=2000, nanosec=True))])
def test_invalid_stamps_leave_existing_targets_and_leases_intact(bridge, topic, bad_header):
    bridge.controller.twist(0.1, 0.0, 0.0, 100.02)
    command = twist(x=0.2)
    command.header = bad_header
    command.name, command.position = ["gripper"], [60.0]
    before = bridge.controller.packet_timing()

    bridge.callbacks[topic](command)

    assert bridge.controller.action(NOW_MONO) == ZERO_BASE | {"x.vel": 0.1}
    assert bridge.controller.packet_timing() == before
    assert bridge.warnings


@pytest.mark.parametrize("topic", ["/cmd_vel_stamped", "/lekiwi/gripper/command_stamped", "/arm/joint_commands"])
def test_pre_switch_timestamp_cannot_take_control(bridge, topic):
    bridge.controller.select("policy", 100.01)
    bridge.controller.select("ros", 100.07)
    bridge.controller.stop_sent()
    command = twist(age_ns=40_000_000)
    command.name, command.position = ["gripper"], [30.0]

    bridge.callbacks[topic](command)

    assert bridge.controller.action(NOW_MONO) is None
    assert bridge.warnings


def test_stamped_twist_rejects_other_reference_frames(bridge):
    bridge.callbacks["/cmd_vel_stamped"](twist(frame_id="odom"))
    assert bridge.controller.action(NOW_MONO) is None
    assert bridge.warnings


@pytest.mark.parametrize("names,position", [
    (["shoulder_pan"], [40.0]), (["gripper", "wrist_roll"], [40.0, 0.0]),
    (["gripper"], []), (["gripper"], [20.0, 30.0]), (["gripper"], [-0.1]),
    (["gripper"], [100.1]), (["gripper"], [float("nan")]),
])
def test_stamped_gripper_requires_one_named_position_in_range(bridge, names, position):
    bridge.callbacks["/lekiwi/gripper/command_stamped"](
        SimpleNamespace(name=names, position=position, header=header())
    )
    assert bridge.controller.action(NOW_MONO) is None
    assert bridge.warnings


def test_legacy_callbacks_require_current_parameter_opt_in(bridge):
    base = bridge.callbacks["/cmd_vel"]
    grip = bridge.callbacks["/lekiwi/gripper/command"]
    base(twist().twist)
    grip(SimpleNamespace(data=25.0))
    bridge._status()
    assert bridge.controller.action(NOW_MONO) is None
    assert any("unstamped" in warning.lower() for warning in bridge.warnings)
    assert not json.loads(bridge.messages["/lekiwi/status"][-1].data)["allow_legacy_unstamped_commands"]

    bridge.parameters["allow_legacy_unstamped_commands"] = "false"
    base(twist().twist)
    assert bridge.controller.action(NOW_MONO) is None

    bridge.parameters["allow_legacy_unstamped_commands"] = True
    base(twist().twist)
    grip(SimpleNamespace(data=25.0))
    bridge._status()
    assert bridge.controller.action(NOW_MONO) == ZERO_BASE | {"x.vel": 0.15, "arm_gripper.pos": 25.0}
    assert json.loads(bridge.messages["/lekiwi/status"][-1].data)["allow_legacy_unstamped_commands"]


def observation_frames():
    timing = {
        "version": 1,
        "clock_domain": CLOCK_ID,
        "clock_kind": "unverified",
        "arm": {"read_start_s": 100.01, "read_end_s": 100.03},
        "cameras": {
            "front": {"retrieve_start_s": 100.02, "retrieve_end_s": 100.04},
            "wrist": {"retrieve_start_s": 100.025, "retrieve_end_s": 100.05},
        },
    }
    packet = STATE | {"_cams": ["front", "wrist"], "_lekiwi": stamp(100.01) | {"timing": timing}}
    jpeg = cv2.imencode(".jpg", np.zeros((4, 4, 3), dtype=np.uint8))[1].tobytes()
    return packet, jpeg


def publish_observation(bridge, packet, jpeg):
    frames = [json.dumps(packet).encode(), jpeg, jpeg]
    relayed = []
    bridge.transport.receive_observation = lambda: frames
    bridge.transport.relay_observation = lambda mode, frames: relayed.append((mode, frames))
    bridge._tick()
    return relayed, frames


def stamp_ns(bridge, topic):
    stamp = bridge.messages[topic][-1].header.stamp
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def test_ros_sensor_headers_use_each_software_acquisition_end(bridge):
    packet, jpeg = observation_frames()
    relayed, frames = publish_observation(bridge, packet, jpeg)
    assert relayed == [("ros", frames)]
    assert bridge.messages["/joint_states"]
    assert stamp_ns(bridge, "/joint_states") == NOW_NS - 70_000_000
    assert stamp_ns(bridge, "/camera/front/image_raw") == NOW_NS - 60_000_000
    assert stamp_ns(bridge, "/camera/wrist/image_raw") == NOW_NS - 50_000_000
    assert stamp_ns(bridge, "/lekiwi/base_velocity") == NOW_NS
    bridge._status()
    status = json.loads(bridge.messages["/lekiwi/status"][-1].data)
    assert status["observation_stamp_source"] == "software_acquisition_end"
    assert status["base_velocity_stamp_source"] == "bridge_receive_time"


def test_legacy_ros_observation_headers_use_explicit_receive_time(bridge):
    packet, jpeg = observation_frames()
    del packet["_lekiwi"]["timing"]
    publish_observation(bridge, packet, jpeg)
    assert stamp_ns(bridge, "/joint_states") == NOW_NS
    assert stamp_ns(bridge, "/camera/front/image_raw") == NOW_NS
    bridge._status()
    status = json.loads(bridge.messages["/lekiwi/status"][-1].data)
    assert status["observation_stamp_source"] == "bridge_receive_time"


@pytest.mark.parametrize("change", [
    lambda meta: meta.__setitem__("timing", None),
    lambda meta: meta["timing"].__setitem__("unknown", 100.01),
    lambda meta: meta["timing"].__setitem__("clock_domain", "different-boot"),
    lambda meta: meta.__setitem__("sampled_at", 100.02),
    lambda meta: meta["timing"]["arm"].__setitem__("read_end_s", 100.009),
    lambda meta: meta["timing"]["arm"].__setitem__("read_start_s", True),
    lambda meta: meta["timing"]["arm"].__setitem__("unknown", 100.01),
    lambda meta: meta["timing"]["cameras"].pop("wrist"),
    lambda meta: meta["timing"]["cameras"]["front"].__setitem__("retrieve_end_s", 100.11),
])
def test_malformed_timing_rejects_entire_observation(bridge, change):
    packet, jpeg = observation_frames()
    change(packet["_lekiwi"])
    relayed, _ = publish_observation(bridge, packet, jpeg)
    assert bridge.controller.observed_at == 100.0
    assert not bridge.messages["/joint_states"]
    assert not relayed
    assert bridge.warnings


@pytest.mark.parametrize('source', ['arm', 'front', 'wrist'])
@pytest.mark.parametrize('boundary', ['start', 'end'])
def test_new_watermark_cannot_hide_one_regressing_source(bridge, source, boundary):
    packet, jpeg = observation_frames()
    first = packet['_lekiwi']['timing']
    if source == 'arm':
        first['cameras']['wrist'] = {'retrieve_start_s': 100.001, 'retrieve_end_s': 100.002}
        packet['_lekiwi']['sampled_at'] = 100.001
    publish_observation(bridge, packet, jpeg)
    observed = bridge.controller.observed_at
    published = {name: len(messages) for name, messages in bridge.messages.items()}
    stamp_before = stamp_ns(bridge, '/joint_states')
    for name, interval in [('arm', first['arm']), *first['cameras'].items()]:
        prefix = 'read' if name == 'arm' else 'retrieve'
        for edge in ('start', 'end'):
            interval[prefix + '_' + edge + '_s'] += 0.001
        if name == source:
            interval[prefix + '_' + boundary + '_s'] -= 0.0015
    packet['arm_gripper.pos'] = 25.0
    packet['_lekiwi']['sampled_at'] = min(
        first['arm']['read_start_s'], *(camera['retrieve_start_s'] for camera in first['cameras'].values())
    )
    assert packet['_lekiwi']['sampled_at'] > observed
    relayed, _ = publish_observation(bridge, packet, jpeg)
    assert bridge.controller.observed_at == observed
    assert bridge.controller.state['arm_gripper.pos'] == STATE['arm_gripper.pos']
    assert {name: len(messages) for name, messages in bridge.messages.items()} == published
    assert stamp_ns(bridge, '/joint_states') == stamp_before
    assert not relayed


def test_new_arm_feedback_can_reuse_equal_camera_source_intervals(bridge):
    packet, jpeg = observation_frames()
    publish_observation(bridge, packet, jpeg)
    packet['_lekiwi']['timing']['arm'] = {'read_start_s':100.015, 'read_end_s':100.035}
    packet['_lekiwi']['sampled_at'] = 100.015
    packet['arm_gripper.pos'] = 25.0
    relayed, _ = publish_observation(bridge, packet, jpeg)
    assert bridge.controller.observed_at == 100.015
    assert bridge.controller.state['arm_gripper.pos'] == 25.0
    assert relayed
