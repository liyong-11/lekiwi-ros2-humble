"""Worker-level graceful stop with actual LeRobot dataset and packet handling."""

from contextlib import nullcontext
import json
import signal
from types import SimpleNamespace

import pytest

from test_arm_runtime_wire import BASE_STOP, Clock, WORKSPACE, jpeg, packet, verified_test_clock


@pytest.mark.parametrize("stop_source", ["keyboard", "sigint"])
def test_record_worker_saves_and_finalizes_before_stopping(tmp_path, monkeypatch, stop_source):
    monkeypatch.syspath_prepend(str(WORKSPACE / "runtime"))
    from arm_policy import attach_keyboard_base
    import lekiwi_recording
    from lerobot.datasets import LeRobotDataset
    from lerobot.robots.lekiwi import LeKiwiClient
    from start_host import camera_configs
    import task_runner

    verified_test_clock(monkeypatch)
    config_path = WORKSPACE / "config/runtime.json"
    root = tmp_path / "dataset"
    cfg = json.loads(config_path.read_text()) | {
        "_config_path": str(config_path),
        "dataset_repo_id": "local/worker_test",
        "dataset_root": str(root),
        "episodes": 2,
        "episode_time_s": 1,
        "reset_time_s": 1,
        "keyboard_invert_strafe": True,
    }
    cameras = camera_configs(cfg)
    frames = [jpeg(c, level) for c, level in zip(cameras.values(), (24, 56), strict=True)]
    clock = Clock()
    keyboard_listener = None
    sent = []
    connected = []
    real_loop = lekiwi_recording.record_loop
    previous_sigint = signal.getsignal(signal.SIGINT)

    class Wire:
        def send_string(self, payload, **kwargs):
            action = json.loads(payload)["action"]
            sent.append(action)
            if len(sent) == 1:
                if stop_source == "sigint":
                    handler = signal.getsignal(signal.SIGINT)
                    assert handler != previous_sigint
                    handler(signal.SIGINT, None)
                else:
                    keyboard_listener("q")

        def close(self, linger=0):
            pass

    class Keyboard:
        is_connected = False

        def connect(self):
            pass

    leader = SimpleNamespace(get_action=lambda: {
        "shoulder_pan.pos": 10.0, "shoulder_lift.pos": 20.0, "elbow_flex.pos": 30.0,
        "wrist_flex.pos": 40.0, "wrist_roll.pos": 160.0, "gripper.pos": 54.34,
    })

    def wire_connect(robot):
        connected.append(robot)
        robot.zmq_cmd_socket = Wire()
        robot._is_connected = True

    def listener(callback, **kwargs):
        nonlocal keyboard_listener
        keyboard_listener = callback

    def capture(**kwargs):
        with monkeypatch.context() as patch:
            clock.patch(patch)
            real_loop(**kwargs)

    monkeypatch.setattr(LeKiwiClient, "connect", wire_connect)
    monkeypatch.setattr(LeKiwiClient, "_poll_and_get_latest_message", lambda _: packet(cameras, frames, clock.now, timed=True))
    monkeypatch.setattr("hardware_tools.make_leader", lambda _: leader)
    monkeypatch.setattr("leader_setup.connected_leader", lambda device, cfg: nullcontext(device))
    monkeypatch.setattr("lerobot.utils.keyboard_input.create_key_listener", listener)
    monkeypatch.setattr(
        "arm_policy.attach_keyboard_base",
        lambda stack, robot, stop: attach_keyboard_base(stack, robot, stop, keyboard_factory=Keyboard),
    )
    monkeypatch.setattr(lekiwi_recording, "record_loop", capture)

    task_runner.record(cfg, 5565, 5566)
    assert len(connected) == 1 and not connected[0].is_connected
    assert connected[0]._from_keyboard_to_base_action(["a"])["y.vel"] == pytest.approx(-0.1)
    assert signal.getsignal(signal.SIGINT) == previous_sigint
    state = LeRobotDataset("local/worker_test", root=root, video_backend="pyav")
    assert state.meta.total_episodes == state.meta.total_frames == 1
    assert len(sent) == 2 and sent[1] == BASE_STOP
    assert state[0]["action"].shape == (6,)
    assert state[0]["observation.state"].shape == (6,)
    assert float(state[0]["action"][0]) == pytest.approx(11.23)

    task_runner.record(cfg | {"resume_recording": True, "episodes": 1}, 5565, 5566)
    assert len(connected) == 1
