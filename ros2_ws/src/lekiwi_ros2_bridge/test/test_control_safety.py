import json
import math
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from lekiwi_ros2_bridge.core import Controller, POSITION_KEYS, VELOCITY_KEYS
from lekiwi_ros2_bridge.transport import Transport
from lerobot.motors import MotorCalibration
from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig
from lerobot.robots.lekiwi.config_lekiwi import LeKiwiClientConfig
from lerobot.robots.lekiwi.lekiwi_client import LeKiwiClient
from lerobot.utils.errors import DeviceNotConnectedError


ZERO = dict.fromkeys(VELOCITY_KEYS, 0.0)
STATE = dict.fromkeys(POSITION_KEYS, 10.0) | ZERO


def wire_packet(action, sampled_at, expires_at):
    boot_id = Path("/proc/sys/kernel/random/boot_id")
    if boot_id.exists():
        clock = boot_id.read_text().strip()
    else:
        import platform
        import uuid

        clock = platform.node() + ":" + str(uuid.getnode())
    return {
        "_lekiwi": {"clock": clock, "version": 1, "sampled_at": sampled_at, "expires_at": expires_at},
        "action": action,
    }


def test_expired_arm_and_gripper_do_not_ride_a_fresh_ros_twist():
    controller = Controller()
    controller.observe(STATE, 100.0)
    controller.arm(["shoulder_pan"], [math.pi / 2], 100.0)
    controller.gripper(100.0, 100.0)
    controller.observe(STATE, 100.31)
    controller.twist(0.2, 0.0, 0.0, 100.31)
    assert controller.action(100.31) == ZERO | {"x.vel": 0.2}


def test_external_arm_and_gripper_expire_while_observations_remain_fresh():
    controller = Controller()
    controller.observe(STATE, 100.0)
    controller.select("record", 100.0)
    assert controller.external("record", STATE | {"arm_shoulder_pan.pos": 90.0, "arm_gripper.pos": 100.0}, 100.0)
    controller.observe(STATE, 100.31)
    assert controller.action(100.31) == ZERO


def test_stale_observation_does_not_suppress_emergency_base_stop():
    controller = Controller()
    controller.observe(STATE, 100.0)
    controller.twist(0.2, 0.0, 0.0, 100.49)
    controller.estop(True, 100.6)
    assert controller.action(100.6) == ZERO


def test_transport_preserves_source_lease_instead_of_restamping(monkeypatch):
    import zmq

    monkeypatch.setattr(time, "monotonic", lambda: 100.08)
    packets = iter([wire_packet(STATE, 99.7, 100.0), wire_packet(STATE, 100.0, 100.1)])

    def receive(_flags):
        packet = next(packets, None)
        if packet is None:
            raise zmq.Again()
        return json.dumps(packet).encode()

    wire = []
    transport = object.__new__(Transport)
    transport.command = SimpleNamespace(send_string=lambda body, _flags: wire.append(json.loads(body)))
    transport.relays = {"record": (SimpleNamespace(recv=receive), None)}
    commands = transport.external_commands()
    assert commands == [("record", STATE, 100.0, 100.1, None)]
    _, action, sampled_at, expires_at, _ = commands[0]
    transport.send_action(action, sampled_at=sampled_at, expires_at=expires_at)
    assert wire == [wire_packet(STATE, 100.0, 100.1)]


def make_client(tmp_path):
    cfg = LeKiwiClientConfig(remote_ip="127.0.0.1", cameras={}, calibration_dir=tmp_path)
    cfg.arm_only = True
    cfg.observation_timeout_s = 0.5
    client = LeKiwiClient(cfg)
    client._is_connected = True
    return client


def receive_initial_observation(client, monkeypatch):
    from lerobot.robots.lekiwi.freshness import stamp

    frame = json.dumps(STATE | {"_cams": [], "_lekiwi": stamp()}).encode()
    monkeypatch.setattr(client, "_poll_and_get_latest_message", lambda: [frame])
    client.get_observation()


def test_queued_or_partial_packets_cannot_renew_client_cache(tmp_path, monkeypatch):
    client = make_client(tmp_path)
    clock = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    packet = [STATE.copy()]

    def receive():
        state = packet[0]
        meta = wire_packet({}, state.pop("sampled_at", 100.0), 100.3)["_lekiwi"]
        return [json.dumps(state | {"_cams": [], "_lekiwi": meta}).encode()]

    monkeypatch.setattr(client, "_poll_and_get_latest_message", receive)
    assert client.get_observation()["arm_gripper.pos"] == 10.0
    clock[0] = 100.4
    assert client.get_observation()["arm_gripper.pos"] == 10.0
    clock[0] = 100.6
    with pytest.raises(DeviceNotConnectedError):
        client.get_observation()
    packet[0] = {**STATE, "sampled_at": 100.6}
    del packet[0]["arm_gripper.pos"]
    with pytest.raises(DeviceNotConnectedError):
        client.get_observation()


def test_arm_only_features_exclude_the_base(tmp_path):
    client = make_client(tmp_path)
    assert tuple(client.action_features) == POSITION_KEYS
    assert tuple(client.observation_features) == POSITION_KEYS


def test_arm_only_provider_stop_guard_and_exact_zero_packet(tmp_path, monkeypatch):
    from lerobot.utils import errors

    client = make_client(tmp_path)
    wire = []
    client.zmq_cmd_socket = SimpleNamespace(send_string=lambda body, **_kwargs: wire.append(json.loads(body)))
    receive_initial_observation(client, monkeypatch)
    with pytest.raises(ValueError):
        client.send_action(STATE)
    arm = {key: STATE[key] for key in POSITION_KEYS}
    stop = [False]
    client.set_base_action_provider(lambda: ZERO | {"x.vel": 0.1}, stop_requested=lambda: stop[0])
    client.send_action(arm)
    assert wire[-1]["action"] == STATE | {"x.vel": 0.1}
    stop[0] = True
    with pytest.raises(errors.ActionDispatchCancelled):
        client.send_action(arm)
    assert len(wire) == 1
    client.stop_base()
    assert wire[-1]["action"] == ZERO


class MemoryPort:
    """The native bus performs register dispatch/normalization; only serial IO is replaced."""

    def __init__(self):
        self.present = dict.fromkeys(range(1, 10), 2048) | {5: 3981, 6: 1500}
        self.events = []
        self.registers = {}
        self.closed = False
        self.fail_read = self.fail_enable = False

    def read_register_with_error(self, motor_id, register, **kwargs):
        if register == "model_number":
            return 777, 0
        if register == "present_position":
            if self.fail_read:
                raise OSError("position read failed")
            return self.present[motor_id], 0
        return self.registers.get((motor_id, register), 0), 0

    def sync_read_register_with_error(self, ids, register, **kwargs):
        self.events.append(("read", register, tuple(ids)))
        if register == "present_position" and self.fail_read:
            raise OSError("position read failed")
        values = self.present if register == "present_position" else dict.fromkeys(ids, 0)
        return [(values[motor_id], 0) for motor_id in ids]

    def write_register_with_error(self, motor_id, register, value, **kwargs):
        self.events.append(("write", register, {motor_id: value}))
        self.registers[motor_id, register] = value
        return 0

    def sync_write_register(self, ids, register, values, **kwargs):
        self.events.append(("write", register, dict(zip(ids, values, strict=True))))
        for motor_id, value in zip(ids, values, strict=True):
            self.registers[motor_id, register] = value

    def set_torque(self, ids, enabled, **kwargs):
        self.events.append(("torque", enabled, tuple(ids)))
        return {2: "offline"} if enabled and self.fail_enable else {}

    def close(self):
        self.closed = True


def make_robot(tmp_path, use_base=False):
    config = LeKiwiConfig(port="MEMORY_ONLY", calibration_dir=tmp_path, cameras={}, use_base=use_base)
    config.arm_velocity_joints = ["arm_wrist_roll"]
    config.arm_velocity_kp = 5.0
    config.arm_velocity_max_deg_s = 80.0
    robot = LeKiwi(config)
    port = MemoryPort()
    robot.bus._open_bus = lambda: port
    robot.bus.calibration = {
        name: MotorCalibration(motor.id, 0, 0, 0, 4095) for name, motor in robot.bus.motors.items()
    }
    return robot, port


def test_wrist_uses_bounded_wrapped_velocity_and_seeded_mode_restore(tmp_path):
    robot, port = make_robot(tmp_path)
    robot.connect(calibrate=False)
    start = len(port.events)
    try:
        robot.send_action({"arm_wrist_roll.pos": -150.0})
        assert ("write", "goal_velocity", {5: 910}) in port.events[start:]
        assert not any(evt[:2] == ("write", "goal_position") for evt in port.events[start:])
        robot.send_action({"arm_shoulder_pan.pos": 35.0, "arm_gripper.pos": 90.0})
        start = len(port.events)
        robot.stop_motion()
        assert ("write", "goal_velocity", {5: 0}) in port.events[start:]
        assert ("write", "goal_position", {1: 2048}) in port.events[start:]
        assert ("write", "goal_position", {6: 1500}) in port.events[start:]
    finally:
        start = len(port.events)
        robot.disconnect()
    shutdown = port.events[start:]
    mode = shutdown.index(("write", "operating_mode", {5: 0}))
    position_seed = shutdown.index(("write", "goal_position", {5: 3981}))
    assert shutdown.index(("write", "goal_velocity", {5: 0})) < mode < position_seed
    assert port.closed


def test_first_feedback_failure_leaves_no_enabled_motors_and_closes_bus(tmp_path):
    robot, port = make_robot(tmp_path)
    port.fail_read = True
    try:
        with pytest.raises(ConnectionError):
            robot.connect(calibrate=False)
        assert not robot.bus.is_connected
        assert port.closed
        assert not any(evt[:2] == ("torque", True) for evt in port.events)
    finally:
        if robot.bus.is_connected:
            robot.disconnect()


def test_partial_torque_enable_failure_disconnects_and_disables_all(tmp_path):
    robot, port = make_robot(tmp_path)
    port.fail_enable = True
    try:
        with pytest.raises(ConnectionError):
            robot.connect(calibrate=False)
        assert not robot.bus.is_connected
        assert port.closed
        assert port.events[-1] == ("torque", False, (1, 2, 3, 4, 5, 6))
    finally:
        if robot.bus.is_connected:
            robot.disconnect()


def test_host_retires_arm_during_fresh_base_only_traffic(tmp_path, monkeypatch):
    import zmq
    from lerobot.robots.lekiwi import lekiwi_host

    assert hasattr(lekiwi_host, "run_host_loop"), "Host needs a source-clock control loop"
    robot, port = make_robot(tmp_path)
    robot.connect(calibrate=False)
    clock = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(time, "sleep", lambda dt: clock.__setitem__(0, clock[0] + dt))
    arm = {"arm_wrist_roll.pos": -150.0, "arm_shoulder_pan.pos": 45.0, "arm_gripper.pos": 95.0}
    pending = iter(
        [(100.0, arm | ZERO, 100.11), (100.05, ZERO | {"x.vel": 0.15}, 100.3),
         (100.1, ZERO | {"x.vel": 0.1}, 100.3), (100.15, ZERO | {"x.vel": 0.05}, 100.3)]
    )

    def receive(_flags):
        packet = next(pending, None)
        if packet is None:
            raise zmq.Again()
        sampled_at, action, deadline = packet
        return json.dumps(wire_packet(action, sampled_at, deadline))

    host = SimpleNamespace(
        zmq_cmd_socket=SimpleNamespace(recv_string=receive),
        zmq_observation_socket=SimpleNamespace(send_multipart=lambda *args, **kwargs: None),
        connection_time_s=0.19, max_loop_freq_hz=20, watchdog_timeout_ms=300,
        observation_timeout_s=0.5,
    )
    encoder = SimpleNamespace(submit=lambda _state: None, take=lambda: (100.0, [b"encoded"]))
    start = len(port.events)
    try:
        lekiwi_host.run_host_loop(robot, host, encoder)
        operations = port.events[start:]
        drive = operations.index(("write", "goal_velocity", {5: 910}))
        stop = operations.index(("write", "goal_velocity", {5: 0}), drive + 1)
        assert operations[-1][0] != "torque"
        assert ("write", "goal_position", {1: 2048}) in operations[stop:]
        assert ("write", "goal_position", {6: 1500}) in operations[stop:]
        assert not any(
            event[:2] == ("write", "goal_velocity") and any(event[2].values())
            for event in operations[stop:]
        )
    finally:
        robot.disconnect()


def test_encoder_preserves_the_oldest_camera_timestamp_and_rotated_shape():
    import cv2
    import numpy as np
    from lerobot.cameras import Cv2Rotation
    from lerobot.cameras.opencv import OpenCVCamera, OpenCVCameraConfig
    from lerobot.robots.lekiwi import lekiwi_host

    assert hasattr(lekiwi_host, "ObservationEncoder"), "Host needs source-preserving encoding"
    camera = OpenCVCamera(OpenCVCameraConfig(0, width=480, height=640, rotation=Cv2Rotation.ROTATE_90))
    # Keep rotation and frame storage real while excluding capture-device access.
    camera.thread = SimpleNamespace(is_alive=lambda: True)
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    image[:240, :, 0] = 180
    camera.latest_frame = camera._postprocess_image(image)
    expected_source = time.monotonic() - 0.08
    camera.latest_timestamp = expected_source
    encoder = lekiwi_host.ObservationEncoder({"wrist": camera}, 30, 0.5)
    try:
        from lerobot.robots.lekiwi.freshness import stamp

        encoder.submit(STATE | {"_lekiwi": stamp()})
        result = None
        expiry = time.monotonic() + 0.4
        while result is None and time.monotonic() < expiry:
            result = encoder.take()
            if result is None:
                time.sleep(0.005)
        assert result is not None
        sampled_at, frames = result
        assert sampled_at == pytest.approx(expected_source, abs=0.02)
        assert json.loads(frames[0])["_lekiwi"]["sampled_at"] == sampled_at
        decoded = cv2.imdecode(np.frombuffer(frames[1], dtype=np.uint8), cv2.IMREAD_COLOR)
        assert decoded.shape == (640, 480, 3)
    finally:
        encoder.close()


def test_mock_wrist_expires_while_base_remains_fresh():
    from lekiwi_ros2_bridge import mock_host

    assert hasattr(mock_host, "MockMotion"), "Mock host must honor producer timing"
    robot = mock_host.MockMotion(100.0)
    robot.apply(wire_packet({"arm_wrist_roll.pos": 80.0} | ZERO, 100.0, 100.12), 100.0)
    robot.advance(100.1)
    assert 0.0 < robot.state["arm_wrist_roll.pos"] <= 8.01
    robot.apply(wire_packet(ZERO | {"x.vel": 0.1}, 100.1, 100.35), 100.1)
    robot.advance(100.2)
    settled = robot.state["arm_wrist_roll.pos"]
    robot.advance(100.3)
    assert robot.state["arm_wrist_roll.pos"] == settled
    assert robot.state["x.vel"] == 0.1
    with pytest.raises(ValueError):
        robot.apply(wire_packet({"arm_gripper.pos": 100.0}, 100.0, 100.2), 100.3)
    assert robot.state["arm_gripper.pos"] == 50.0


def test_position_step_limit_does_not_cap_velocity_mode_wrist(tmp_path):
    robot, port = make_robot(tmp_path)
    robot.config.max_relative_target = 5.0
    robot.connect(calibrate=False)
    try:
        target = {"arm_shoulder_pan.pos": 90.0, "arm_wrist_roll.pos": -150.0}
        applied = robot.send_action(target)
        assert applied["arm_shoulder_pan.pos"] == pytest.approx(5.044, abs=0.001)
        assert applied["arm_wrist_roll.pos"] == -150.0
        assert ("write", "goal_velocity", {5: 910}) in port.events
    finally:
        robot.disconnect()


@pytest.mark.parametrize("key,value", [
    ("use_base", "false"), ("use_degrees", "true"),
    ("arm_velocity_kp", True), ("arm_velocity_max_deg_s", True),
])
def test_native_config_rejects_ambiguous_motor_settings(tmp_path, key, value):
    config = LeKiwiConfig(port="MEMORY_ONLY", calibration_dir=tmp_path, cameras={})
    setattr(config, key, value)
    with pytest.raises(ValueError, match=key):
        LeKiwi(config)


def test_native_stops_base_before_failed_arm_feedback(tmp_path):
    robot, port = make_robot(tmp_path, use_base=True)
    robot.connect(calibrate=False)
    try:
        robot.send_action(ZERO | {"x.vel": 0.2})
        start = len(port.events)
        port.fail_read = True
        with pytest.raises(ConnectionError):
            robot.send_action(ZERO | {"arm_wrist_roll.pos": -150.0})
        operations = port.events[start:]
        failed_read = operations.index(("read", "present_position", (5,)))
        assert all(("write", "goal_velocity", {motor: 0}) in operations[:failed_read] for motor in (7, 8, 9))
    finally:
        port.fail_read = False
        robot.disconnect()


def test_disconnect_keep_torque_seeds_the_wrist_before_enabling_it(tmp_path):
    robot, port = make_robot(tmp_path)
    robot.config.disable_torque_on_disconnect = False
    robot.connect(calibrate=False)
    start = len(port.events)
    robot.disconnect()
    events = port.events[start:]
    mode = events.index(("write", "operating_mode", {5: 0}))
    seed = events.index(("write", "goal_position", {5: 3981}))
    torque = events.index(("torque", True, (5,)))
    assert mode < seed < torque
    assert port.closed


def test_keyboard_strafe_inversion_is_optional(tmp_path):
    common = dict(remote_ip="127.0.0.1", cameras={}, calibration_dir=tmp_path)
    default = LeKiwiClient(LeKiwiClientConfig(**common))
    inverted = LeKiwiClient(LeKiwiClientConfig(**common, keyboard_invert_strafe=True))
    assert default._from_keyboard_to_base_action(["a"])["y.vel"] == pytest.approx(0.1)
    assert inverted._from_keyboard_to_base_action(["a"])["y.vel"] == pytest.approx(-0.1)


@pytest.mark.parametrize("active", [False, True])
def test_host_stop_rejects_older_inflight_motion_and_accepts_new_goal(tmp_path, monkeypatch, active):
    import zmq

    from lerobot.robots.lekiwi.lekiwi_host import run_host_loop

    robot, port = make_robot(tmp_path)
    robot.connect(calibrate=False)
    clock = [100.02]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(time, "sleep", lambda dt: clock.__setitem__(0, clock[0] + dt))
    wrist = "arm_wrist_roll.pos"
    initial = wire_packet({wrist: 160.0}, 100.01, 100.26) if active else None
    pending = iter((
        initial,
        wire_packet(ZERO, 100.04, 100.30),
        wire_packet({wrist: -150.0}, 100.03, 100.27),
        wire_packet({"arm_gripper.pos": 90.0}, 100.04, 100.29),
        wire_packet({wrist: 130.0}, 100.20, 100.46),
    ))

    def receive(_flags):
        packet = next(pending, None)
        if packet is None:
            raise zmq.Again()
        return json.dumps(packet)

    host = SimpleNamespace(
        zmq_cmd_socket=SimpleNamespace(recv_string=receive),
        zmq_observation_socket=SimpleNamespace(send_multipart=lambda *args, **kwargs: None),
        connection_time_s=0.23, max_loop_freq_hz=20, watchdog_timeout_ms=300,
        observation_timeout_s=0.5,
    )
    encoder = SimpleNamespace(submit=lambda _state: None, take=lambda: (100.0, [b"encoded"]))
    start = len(port.events)
    try:
        run_host_loop(robot, host, encoder)
        writes = port.events[start:]
        velocities = [values[5] for op, register, values in writes
                      if op == "write" and register == "goal_velocity" and 5 in values]
        assert 910 not in velocities, "Older in-flight position must not restart wrist rotation"
        assert -910 in velocities, "A command sampled after the stop must be allowed"
        assert not any(op == "write" and register == "goal_position" and values.get(6, 1500) != 1500
                       for op, register, values in writes)
        if active:
            assert -910 < velocities[0] < 0
            assert velocities[1] == 0
    finally:
        robot.disconnect()


@pytest.mark.parametrize("active", [False, True])
def test_mock_stop_rejects_older_inflight_motion_and_accepts_new_goal(active):
    from lekiwi_ros2_bridge.mock_host import MockMotion

    wrist = "arm_wrist_roll.pos"
    robot = MockMotion(100.0)
    if active:
        robot.apply(wire_packet({wrist: 80.0}, 100.0, 100.25), 100.0)
    robot.apply(wire_packet(ZERO, 100.04, 100.3), 100.05)
    settled = robot.state[wrist]
    for sampled_at in (100.03, 100.04):
        with pytest.raises(ValueError):
            robot.apply(wire_packet({wrist: -150.0}, sampled_at, 100.27), 100.10)
    robot.advance(100.15)
    assert robot.state[wrist] == settled
    robot.apply(wire_packet({wrist: -80.0}, 100.16, 100.4), 100.16)
    robot.advance(100.20)
    assert robot.state[wrist] < settled


def bridge_with_memory_transport(send):
    import ast

    # ROS is unavailable in this venv. Run the production callbacks with
    # their real controller and wire formatter and an in-memory socket.
    source = Path(__file__).parents[1] / "lekiwi_ros2_bridge/bridge_node.py"
    tree = ast.parse(source.read_text())
    bridge = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name == "BridgeNode")
    names = {"_command", "_stamped_command", "_joint_command", "_send_stop", "_start_task", "_tick"}
    bridge.bases.clear()
    bridge.body = [node for node in bridge.body if isinstance(node, ast.FunctionDef) and node.name in names]
    namespace = dict(time=time, ZERO_BASE=ZERO, NANOSECONDS=1_000_000_000)
    exec(compile(ast.Module(body=[bridge], type_ignores=[]), str(source), "exec"), namespace)
    node = namespace["BridgeNode"]()
    node.controller = Controller()
    node.controller.observe(STATE, 100.0)
    node.controller.select("ros", 100.0)
    node.tasks = None
    node.transport = object.__new__(Transport)
    node.transport.command = SimpleNamespace(send_string=send)
    node.transport.receive_observation = lambda: None
    node.transport.external_commands = lambda: []
    return node


def test_bridge_idle_stop_does_not_discard_newly_sampled_one_shot_ros_motion(tmp_path, monkeypatch):
    import zmq

    from lerobot.robots.lekiwi.lekiwi_host import run_host_loop

    clock = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(time, "sleep", lambda dt: clock.__setitem__(0, clock[0] + dt))
    monkeypatch.setattr(time, "time_ns", lambda: 2_000_070_000_000)
    packets = []
    bridge = bridge_with_memory_transport(lambda packet, _flags: packets.append(packet))
    bridge._tick()
    clock[0] = 100.04
    bridge._tick()
    clock[0] = 100.07
    bridge._joint_command(SimpleNamespace(
        name=["wrist_roll"],
        position=[math.radians(-150.0)],
        header=SimpleNamespace(stamp=SimpleNamespace(sec=2000, nanosec=20_000_000)),
    ))
    bridge._tick()
    pending = iter(packets)

    def receive(_flags):
        packet = next(pending, None)
        if packet is None:
            raise zmq.Again()
        return packet

    robot, port = make_robot(tmp_path)
    robot.connect(calibrate=False)
    host = SimpleNamespace(
        zmq_cmd_socket=SimpleNamespace(recv_string=receive),
        zmq_observation_socket=SimpleNamespace(send_multipart=lambda *args, **kwargs: None),
        connection_time_s=0.08, max_loop_freq_hz=50, watchdog_timeout_ms=300,
        observation_timeout_s=0.5,
    )
    encoder = SimpleNamespace(submit=lambda _state: None, take=lambda: (100.0, [b"encoded"]))
    start = len(port.events)
    try:
        run_host_loop(robot, host, encoder)
        assert ("write", "goal_velocity", {5: 910}) in port.events[start:]
        assert sum(json.loads(packet)["action"] == ZERO for packet in packets) == 1
    finally:
        robot.disconnect()


def test_bridge_retries_a_stop_when_zmq_rejects_the_handoff(monkeypatch):
    import zmq

    attempts = []
    clock = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])

    def send(packet, _flags):
        attempts.append(json.loads(packet))
        if len(attempts) == 1:
            raise zmq.Again()

    bridge = bridge_with_memory_transport(send)
    bridge._tick()
    clock[0] = 100.04
    bridge._tick()
    for cycle in (100.06, 101.01, 105.0):
        clock[0] = cycle
        bridge._tick()
    assert [packet["action"] for packet in attempts] == [ZERO, ZERO]
    assert attempts[-1]["_lekiwi"]["sampled_at"] == 100.04
    assert {attempt["_lekiwi"]["retire_before"] for attempt in attempts} == {100.0}


@pytest.mark.parametrize("jitter", [0.0001, 0.0005])
def test_encoder_wake_jitter_does_not_shift_the_next_frame_grid(monkeypatch, jitter):
    from threading import Lock

    from lerobot.robots.lekiwi.freshness import stamp
    from lerobot.robots.lekiwi.lekiwi_host import ObservationEncoder

    clock = [100.0]
    times = []
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    encoder = object.__new__(ObservationEncoder)
    encoder.cameras, encoder.interval, encoder.timeout = {}, 1 / 30, 0.5
    encoder.lock = Lock()
    encoder.result = None

    def wait_for_frame_slot(delay):
        if len(times) == 120:
            return True
        if delay > 0:
            clock[0] += delay + jitter
        return False

    def pending_frame(_timeout):
        times.append(clock[0])
        encoder.pending = STATE | {"_lekiwi": stamp(clock[0])}
        return True

    encoder.pending_event = SimpleNamespace(wait=pending_frame, clear=lambda: None)
    encoder.stopped = SimpleNamespace(wait=wait_for_frame_slot, is_set=lambda: False)
    encoder._run()
    assert times[-1] == pytest.approx(times[0] + 119 / 30 + jitter, abs=1e-8)


@pytest.mark.parametrize("requested_mode", ["record", "policy"])
def test_rejected_task_start_preserves_running_recording_control(monkeypatch, requested_mode):
    from lekiwi_ros2_bridge.tasks import TaskManager

    monkeypatch.setattr(time, "monotonic", lambda: 100.05)
    packets = []
    bridge = bridge_with_memory_transport(lambda packet, _flags: packets.append(packet))
    bridge.allow_tasks = True
    bridge.controller.select("record", 100.01)
    bridge.controller.observe(STATE, 100.02)
    goal = STATE | {"arm_gripper.pos": 30.0}
    assert bridge.controller.external("record", goal, 100.03)
    bridge.tasks = TaskManager("unused", "unused", "unused", "unused")
    child = SimpleNamespace(poll=lambda: None)
    bridge.tasks.proc, bridge.tasks.mode = child, "record"

    response = bridge._start_task(requested_mode, SimpleNamespace())
    assert not response.success
    assert bridge.controller.mode == "record"
    assert bridge.controller.action(100.05) == goal
    assert bridge.controller.observed_at == 100.02
    assert bridge.tasks.proc is child
    assert not packets


def test_keyboard_speed_levels_use_press_edges_and_leave_r_for_recording(tmp_path):
    client = make_client(tmp_path)

    def speed(*keys):
        return client._from_keyboard_to_base_action(["w", *keys])["x.vel"]

    assert speed("r") == 0.1
    assert speed("=") == 0.2
    assert speed("=") == 0.2
    assert speed("+") == 0.2
    assert speed() == 0.2
    assert speed("+") == 0.3
    assert speed("-") == 0.2
    assert speed("-") == 0.2


@pytest.mark.parametrize("delivery", ["worker_conflates", "same_bridge_tick", "host_conflates"])
def test_conflation_cannot_skip_motion_retirement_before_homing(tmp_path, monkeypatch, delivery):
    import zmq

    from lerobot.robots.lekiwi.lekiwi_host import run_host_loop

    clock = [100.0]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(time, "sleep", lambda dt: clock.__setitem__(0, clock[0] + dt))
    context = zmq.Context()

    def pair(name, conflate):
        sender = context.socket(zmq.PUSH)
        receiver = context.socket(zmq.PULL)
        if conflate:
            receiver.setsockopt(zmq.CONFLATE, 1)
            sender.setsockopt(zmq.CONFLATE, 1)
        receiver.bind(f"inproc://{name}")
        sender.connect(f"inproc://{name}")
        return sender, receiver

    robot, port = make_robot(tmp_path)
    robot.connect(calibrate=False)
    try:
        client = make_client(tmp_path)
        client.zmq_cmd_socket, bridge_in = pair("worker", delivery == "worker_conflates")
        bridge_out, host_in = pair("host", True)
        receive_initial_observation(client, monkeypatch)
        bridge = bridge_with_memory_transport(bridge_out.send_string)
        bridge.controller.select("policy", 100.0)
        bridge.transport.relays = {"policy": (bridge_in, None)}
        bridge.transport.external_commands = lambda: Transport.external_commands(bridge.transport)

        clock[0] = 100.04
        client.stop_base()
        if delivery == "host_conflates":
            bridge._tick()
        clock[0] = 100.06
        home = dict.fromkeys(POSITION_KEYS, 10.0) | {"arm_wrist_roll.pos": 130.0}
        client.send_action(home)
        bridge._tick()
        assert host_in.poll(0)
        received = host_in.recv_string()
        assert json.loads(received)["action"]["arm_wrist_roll.pos"] == 130.0
        assert not host_in.poll(0)

        wrist = "arm_wrist_roll.pos"
        old = wire_packet({wrist: -150.0, "arm_gripper.pos": 95.0}, 100.0, 100.25)
        pending = iter((json.dumps(old), received))

        def receive(_flags):
            message = next(pending, None)
            if message is None:
                raise zmq.Again()
            return message

        host = SimpleNamespace(
            zmq_cmd_socket=SimpleNamespace(recv_string=receive),
            zmq_observation_socket=SimpleNamespace(send_multipart=lambda *args, **kwargs: None),
            connection_time_s=0.09, max_loop_freq_hz=30, watchdog_timeout_ms=300,
            observation_timeout_s=0.5,
        )
        encoder = SimpleNamespace(submit=lambda _state: None, take=lambda: (100.0, [b"encoded"]))
        start = len(port.events)
        run_host_loop(robot, host, encoder)
        writes = port.events[start:]
        active = writes.index(("write", "goal_velocity", {5: 910}))
        retired = writes.index(("write", "goal_velocity", {5: 0}), active + 1)
        home_started = writes.index(("write", "goal_velocity", {5: -910}), retired + 1)
        assert ("write", "goal_position", {6: 1500}) in writes[retired:home_started]
        assert json.loads(received)["_lekiwi"]["retire_before"] == 100.04
    finally:
        robot.disconnect()
        context.destroy(linger=0)


@pytest.mark.parametrize("retire_before", [True, None, float("nan"), float("inf"), 100.01])
def test_wire_rejects_invalid_motion_retirement_timestamp(retire_before):
    from lekiwi_ros2_bridge.freshness import unpack_command as unpack_relay
    from lerobot.robots.lekiwi.freshness import unpack_command as unpack_host

    packet = wire_packet(STATE, 100.0, 100.25)
    packet["_lekiwi"]["retire_before"] = retire_before
    for unpack in (unpack_relay, unpack_host):
        with pytest.raises(ValueError, match="retirement"):
            unpack(packet, 0.3, now=100.02)


def test_homing_dispatch_waits_until_motor_stop_can_be_confirmed(tmp_path, monkeypatch):
    import zmq

    from lerobot.robots.lekiwi.freshness import command_packet
    from lerobot.robots.lekiwi.lekiwi_host import run_host_loop

    robot, port = make_robot(tmp_path)
    robot.connect(calibrate=False)
    clock = [100.06]
    monkeypatch.setattr(time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(time, "sleep", lambda dt: clock.__setitem__(0, clock[0] + dt))
    wrist = "arm_wrist_roll.pos"
    blocked = False
    write_register = port.write_register_with_error
    failures = []

    def write(motor, register, value, **kwargs):
        if blocked and (motor, register, value) == (5, "goal_velocity", 0):
            failures.append(clock[0])
            raise OSError("injected wrist zero-velocity failure")
        return write_register(motor, register, value, **kwargs)

    monkeypatch.setattr(port, "write_register_with_error", write)
    pending = iter((
        (False, command_packet({wrist: -150.0}, 100.03)),
        (True, command_packet({wrist: 130.0}, 100.07, retire_before=100.065)),
        (True, command_packet({wrist: 130.0}, 100.10, retire_before=100.065)),
        # Recovery must not resurrect this command, sampled before the failure.
        (False, command_packet({wrist: 130.0}, 100.07, retire_before=100.065)),
        (False, command_packet({wrist: 160.0}, 100.16, retire_before=100.065)),
        (False, command_packet({wrist: 162.0}, 100.2, retire_before=100.065)),
    ))

    def receive(_flags):
        nonlocal blocked
        entry = next(pending, None)
        if entry is None:
            raise zmq.Again()
        blocked, packet = entry
        return json.dumps(packet)

    host = SimpleNamespace(
        zmq_cmd_socket=SimpleNamespace(recv_string=receive),
        zmq_observation_socket=SimpleNamespace(send_multipart=lambda *args, **kwargs: None),
        connection_time_s=0.19, max_loop_freq_hz=30, watchdog_timeout_ms=300,
        observation_timeout_s=0.5,
    )
    encoder = SimpleNamespace(submit=lambda _state: None, take=lambda: (100.0, [b"encoded"]))
    start = len(port.events)
    try:
        run_host_loop(robot, host, encoder)
        velocities = [values[5] for op, register, values in port.events[start:]
                      if op == "write" and register == "goal_velocity" and 5 in values]
        assert failures
        assert velocities == [910, 0, -568, -454]
    finally:
        blocked = False
        robot.disconnect()
