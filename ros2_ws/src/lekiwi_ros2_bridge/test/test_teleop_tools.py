"""Software-only regression tests for teleoperation and hardware utilities."""


import builtins
import json
import runpy
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest


RUNTIME = Path(__file__).resolve().parents[3] / "runtime"
JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
SAMPLE = dict(zip((f"{name}.pos" for name in JOINTS), (5, 10, 15, 20, 170, 50), strict=True))
TOOLS = sorted(
    path for path in RUNTIME.glob("*.py")
    if path.name.startswith(("diag_", "fix_", "align_", "calibrate_", "test_wrist"))
    or path.stem in {"identify_ports", "unlock_robot", "match_gripper_mid", "measure_alignment"}
)


@pytest.fixture
def config_path(tmp_path):
    config_dir = tmp_path / "config"
    config_dir.mkdir()
    (tmp_path / "offset.json").write_text('{"shoulder_pan": 1.5, "wrist_roll": 25}')
    (tmp_path / "gripper.json").write_text('{"points": [[0, 20], [100, 60]]}')
    path = config_dir / "runtime.json"
    path.write_text(json.dumps({
        "leader_port": "/mock/leader", "robot_port": "/mock/robot",
        "leader_id": "fixture-leader", "robot_id": "fixture-robot",
        "teleop_offset_path": "../offset.json",
        "teleop_gripper_map_path": "../gripper.json",
    }))
    return path


def test_maps_complete_sample_with_cfg_relative_paths_and_wrap(config_path):
    from arm_mapping import ArmMapping

    cfg = json.loads(config_path.read_text()) | {"_config_path": config_path}
    mapping = ArmMapping.from_config(cfg)
    assert mapping.map_action(SAMPLE) == {
        "arm_shoulder_pan.pos": 6.5, "arm_shoulder_lift.pos": 10.0,
        "arm_elbow_flex.pos": 15.0, "arm_wrist_flex.pos": 20.0,
        "arm_wrist_roll.pos": -165.0, "arm_gripper.pos": 40.0,
    }
    with pytest.raises((KeyError, ValueError)):
        mapping.map_action({"shoulder_pan.pos": 4})
    with pytest.raises(ValueError):
        mapping.map_action(SAMPLE | {"wrist_roll.pos": float("nan")})


class FakeLeaderBus:
    motors = {name: SimpleNamespace(id=index) for index, name in enumerate(JOINTS, 1)}

    def __init__(self, fail_register=None):
        self.is_connected = False
        self.torque = False
        self.fail_register = fail_register
        self.values = {
            (reg, name): value
            for reg, value in (("P_Coefficient", 16), ("I_Coefficient", 3),
                               ("D_Coefficient", 32), ("Operating_Mode", 0))
            for name in JOINTS
        }

    def connect(self, handshake=True):
        self.is_connected = True

    def disconnect(self, disable_torque=True):
        if disable_torque:
            self.disable_torque()
        self.is_connected = False

    def read(self, reg, name, **kwargs):
        return self.values[reg, name]

    def write(self, reg, name, value, **kwargs):
        assert not self.torque
        if self.fail_register == (reg, name):
            self.fail_register = None
            raise OSError("serial write failed")
        self.values[reg, name] = value

    def disable_torque(self, motors=None, **kwargs):
        self.torque = False

    def enable_torque(self, motors=None):
        self.torque = True


@pytest.mark.parametrize("fail_register", [None, ("I_Coefficient", "wrist_flex")])
def test_leader_session_zeroes_gains_and_restores_after_partial_failure(fail_register):
    from leader_setup import connected_leader

    bus = FakeLeaderBus(fail_register)
    original = dict(bus.values)
    leader = SimpleNamespace(bus=bus, is_calibrated=True)
    if fail_register is None:
        with connected_leader(leader, {}):
            assert bus.is_connected and bus.torque
            assert set(bus.values.values()) == {0}
    else:
        with pytest.raises(OSError, match="serial write failed"):
            with connected_leader(leader, {}):
                pytest.fail("a partially configured leader was exposed")
    assert not bus.is_connected and not bus.torque
    assert bus.values == original


def test_direct_fails_closed_and_disconnects_on_missing_first_feedback(config_path, monkeypatch):
    import teleop_direct

    events = []

    def read(*args, **kwargs):
        raise OSError("no position feedback")

    robot = SimpleNamespace(
        bus=SimpleNamespace(sync_read=read, is_connected=True),
        arm_motors=[f"arm_{name}" for name in JOINTS],
        connect=lambda **kwargs: events.append("robot connect"),
        disconnect=lambda: events.append("robot disconnect"),
        stop_motion=lambda: events.append("robot stop"),
        send_action=lambda action: events.append("motion command"),
    )
    bus = FakeLeaderBus()
    leader = SimpleNamespace(bus=bus, is_calibrated=True, get_action=lambda: SAMPLE)
    monkeypatch.setitem(sys.modules, "lerobot.robots.lekiwi", SimpleNamespace(
        LeKiwi=lambda *_: pytest.fail("unexpected real follower construction"),
        LeKiwiConfig=SimpleNamespace,
    ))
    monkeypatch.setattr(teleop_direct, "make_robot", lambda cfg, **kwargs: robot, raising=False)
    monkeypatch.setattr(teleop_direct, "make_leader", lambda cfg: leader, raising=False)
    monkeypatch.setattr(sys, "argv", ["teleop_direct.py", "--config", str(config_path), "--max-step", "5"])
    with pytest.raises((OSError, RuntimeError), match="feedback"):
        teleop_direct.main()
    assert events == ["robot connect", "robot disconnect"]
    assert not bus.is_connected and not bus.torque


@pytest.mark.parametrize("path", TOOLS, ids=lambda path: path.stem)
def test_tool_dry_run_never_imports_hardware_or_opens_serial(path, config_path, monkeypatch, capsys):
    real_import = builtins.__import__

    def no_hardware_import(name, *args, **kwargs):
        if name.split(".")[0] in {"lerobot", "rustypot"}:
            pytest.fail(f"dry run imported {name}")
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", no_hardware_import)
    monkeypatch.setattr(sys, "argv", [str(path), "--config", str(config_path), "--dry-run"])
    runpy.run_path(str(path), run_name="__main__")
    output = capsys.readouterr().out
    assert "/mock/leader" in output or "/mock/robot" in output


def test_passive_diagnostic_uses_configured_leader_port_without_configuring(config_path, monkeypatch):
    bus = FakeLeaderBus()
    bus.sync_read = lambda register, *args, **kwargs: {name: 0 for name in JOINTS}
    module_name = "lerobot.teleoperators.so_leader"
    selected_ports = []
    bus.torque = True

    def make_leader(config):
        selected_ports.append(config.port)
        return SimpleNamespace(
            bus=bus,
            connect=lambda **kwargs: pytest.fail("device connect configures the registers"),
        )

    monkeypatch.setitem(sys.modules, module_name, SimpleNamespace(
        SO101Leader=make_leader, SO101LeaderConfig=SimpleNamespace,
    ))
    tool = RUNTIME / "diag_leader_regs.py"
    monkeypatch.setattr(sys, "argv", [str(tool), "--config", str(config_path)])
    runpy.run_path(str(tool), run_name="__main__")
    assert selected_ports == ["/mock/leader"]
    assert not bus.is_connected and bus.torque


def test_ros_decoder_preserves_source_time_and_drops_expired_frame():
    from teleop_ros_bridge import decode_leader_sample

    sample = {f"arm_{name}.pos": value for name, value in (("shoulder_pan", 90), ("shoulder_lift", 0),
               ("elbow_flex", 0), ("wrist_flex", 0), ("wrist_roll", -90), ("gripper", 73))}
    packet = json.dumps({"source_time_ns": 1_050_000_000, "action": sample})
    assert decode_leader_sample(packet, now_ns=1_100_000_000, timeout_s=0.3) == (
        1_050_000_000, [pytest.approx(1.5707963267948966), 0, 0, 0, pytest.approx(-1.5707963267948966), 73],
    )
    assert decode_leader_sample(packet, now_ns=1_400_000_000, timeout_s=0.3) is None
    assert decode_leader_sample(packet, now_ns=1_000_000_000, timeout_s=0.3) is None


def test_direct_sends_mapped_action_with_deadline_then_stops_on_leader_loss(config_path, monkeypatch):
    import teleop_direct

    cfg = json.loads(config_path.read_text()) | {"use_base": True}
    config_path.write_text(json.dumps(cfg))
    events = []
    leader_bus = FakeLeaderBus()
    sample = iter([SAMPLE | {"shoulder_pan.pos": 150.0}])

    def next_action():
        try:
            return next(sample)
        except StopIteration as error:
            raise OSError("lost leader") from error

    leader = SimpleNamespace(bus=leader_bus, is_calibrated=True, get_action=next_action)
    arm_motors = [f"arm_{name}" for name in JOINTS]
    robot = SimpleNamespace(
        bus=SimpleNamespace(is_connected=True, sync_read=lambda *_: dict.fromkeys(arm_motors, 0.0)),
        arm_motors=arm_motors, is_calibrated=True,
        connect=lambda **kwargs: events.append("connect"),
        disconnect=lambda: events.append("disconnect"),
        stop_motion=lambda: events.append("stop"),
    )
    sent = []
    native_settings = []

    def make_robot(cfg, **kwargs):
        native_settings.append(kwargs)
        return robot

    def send_action(action, **kwargs):
        sent.append((action, kwargs))

    robot.send_action = send_action
    monkeypatch.setattr(teleop_direct, "make_robot", make_robot)
    monkeypatch.setattr(teleop_direct, "make_leader", lambda cfg: leader)
    monkeypatch.setattr(teleop_direct.time, "monotonic", lambda: 120.0)
    monkeypatch.setattr(teleop_direct.time, "sleep", lambda _: None)
    monkeypatch.setattr(sys, "argv", ["teleop_direct.py", "--config", str(config_path), "--max-step", "5"])
    with pytest.raises(OSError, match="lost leader"):
        teleop_direct.main()
    assert sent == [({
        "arm_shoulder_pan.pos": 151.5, "arm_shoulder_lift.pos": 10.0,
        "arm_elbow_flex.pos": 15.0, "arm_wrist_flex.pos": 20.0,
        "arm_wrist_roll.pos": -165.0, "arm_gripper.pos": 40.0,
        "x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0,
    }, {"expires_at": 120.3})]
    assert native_settings == [{"teleop": True, "max_step": 5.0}]
    assert events == ["connect", "stop", "disconnect"]
    assert not leader_bus.torque and not leader_bus.is_connected


def test_direct_native_step_limit_bounds_first_far_target_without_hardware(config_path, monkeypatch):
    from hardware_tools import load_config, make_robot

    cfg = load_config(config_path)
    robot = make_robot(cfg, teleop=True, max_step=5.0)
    writes = []
    robot.bus = SimpleNamespace(
        is_connected=True,
        sync_read=lambda reg, names, **kwargs: dict.fromkeys(names, 0.0),
        sync_write=lambda reg, targets, **kwargs: writes.append((reg, targets)),
    )
    assert robot.send_action({"arm_shoulder_pan.pos": 150.0}) == {"arm_shoulder_pan.pos": 5.0}
    assert writes == [("Goal_Position", {"arm_shoulder_pan": 5.0})]
