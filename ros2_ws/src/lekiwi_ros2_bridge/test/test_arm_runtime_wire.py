"""Run native writer and ACT inference with simulated wire, clock, and keyboard inputs."""

from bisect import bisect_right
import json
import os
from pathlib import Path
from threading import Event
from types import SimpleNamespace

import cv2
import numpy as np
import pytest


WORKSPACE = Path(__file__).resolve().parents[3]
TEST_BOOT_ID = "208d079a-c2dc-4234-87ad-87b612b56a35"
BASE_STOP = {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}
POSITIONS = {
    "arm_shoulder_pan.pos": 1.0, "arm_shoulder_lift.pos": 2.0, "arm_elbow_flex.pos": 3.0,
    "arm_wrist_flex.pos": 4.0, "arm_wrist_roll.pos": 5.0, "arm_gripper.pos": 6.0,
}


@pytest.fixture(autouse=True)
def runtime_imports(monkeypatch):
    monkeypatch.syspath_prepend(str(WORKSPACE / "runtime"))


def jpeg(camera, level):
    ok, image = cv2.imencode(".jpg", np.full((camera.height, camera.width, 3), level, dtype=np.uint8))
    assert ok
    return image.tobytes()


def packet(cameras, jpegs, sampled_at, *, timed=False, timing_wrist_at=None, **positions):
    from lerobot.robots.lekiwi.freshness import stamp

    header = POSITIONS | positions | BASE_STOP | {"_cams": list(cameras), "_lekiwi": stamp(sampled_at)}
    if timed:
        from lerobot.robots.lekiwi.timing import observation_timing

        camera_times = {
            name: sampled_at if name != "wrist" or timing_wrist_at is None else timing_wrist_at
            for name in cameras
        }
        header["_lekiwi"] = stamp(min(sampled_at, *camera_times.values()))
        header["_lekiwi"]["timing"] = observation_timing(
            {"read_start_s": sampled_at, "read_end_s": sampled_at},
            {key: {"retrieve_start_s": value, "retrieve_end_s": value} for key, value in camera_times.items()},
        )
    return [json.dumps(header).encode(), *jpegs]


def verified_test_clock(monkeypatch):
    monkeypatch.setattr("lerobot.robots.lekiwi.freshness.CLOCK_ID", TEST_BOOT_ID)
    monkeypatch.setattr("lerobot.robots.lekiwi.timing.CLOCK_KIND", "linux_boot_id")


class Clock:
    now = 100.0

    def end_sleep(self, seconds):
        self.now += seconds

    def read(self):
        return self.now

    def patch(self, monkeypatch):
        monkeypatch.setattr("time.monotonic", self.read)
        monkeypatch.setattr("time.perf_counter", self.read)
        monkeypatch.setattr("lerobot.utils.cycle_timer.precise_sleep", self.end_sleep)


@pytest.mark.parametrize("drop_observations,reuse_wrist", [(False, False), (True, False), (False, True)])
def test_mapped_six_axis_capture_writes_native_h264_from_fresh_source(
    monkeypatch, tmp_path, drop_observations, reuse_wrist,
):
    from arm_mapping import ArmMapping
    from lekiwi_recording import RecordControls, arm_dataset_features, open_record_dataset, record_episodes, record_loop
    from lerobot.cameras.opencv import OpenCVCameraConfig
    from lerobot.robots.lekiwi import LeKiwiClient, LeKiwiClientConfig
    from recording_timing import AlignmentLimits, timing_features

    verified_test_clock(monkeypatch)
    cameras = {
        "front": OpenCVCameraConfig(index_or_path=0, fps=30, width=16, height=16),
        "wrist": OpenCVCameraConfig(index_or_path=1, fps=30, width=16, height=16),
    }
    clock = Clock()
    robot = LeKiwiClient(LeKiwiClientConfig(remote_ip="localhost", cameras=cameras, arm_only=True))
    robot._is_connected = True
    controls = RecordControls()
    robot.set_base_action_provider(lambda: BASE_STOP | {"x.vel": 0.1}, stop_requested=controls.interrupted)
    jpegs = [jpeg(camera, level) for camera, level in zip(cameras.values(), (20, 80), strict=True)]
    sent = []
    source_samples = []
    stale = 99.995
    next_at = 100.008

    def receive():
        nonlocal stale, next_at
        if stale is not None:
            sample, stale = stale, None
            return packet(cameras, jpegs, sample, timed=True)
        if clock.now < next_at or (drop_observations and len(source_samples) == 3):
            return None
        sampled_at = next_at
        next_at += 1 / 30
        source_samples.append(sampled_at)
        source_index = len(source_samples)
        wrist_at = source_samples[-2] if reuse_wrist and source_index == 3 else sampled_at
        return packet(
            cameras, jpegs, sampled_at - 0.001, timed=True, timing_wrist_at=wrist_at,
            **{"arm_shoulder_pan.pos": float(source_index)},
        )

    def send(message, **kwargs):
        sent.append((clock.now, json.loads(message)["action"]))

    monkeypatch.setattr(robot, "_poll_and_get_latest_message", receive)
    robot.zmq_cmd_socket = SimpleNamespace(send_string=send)
    leader = SimpleNamespace(get_action=lambda: {
        "shoulder_pan.pos": 10.0, "shoulder_lift.pos": 20.0, "elbow_flex.pos": 30.0,
        "wrist_flex.pos": 40.0, "wrist_roll.pos": 160.0, "gripper.pos": 54.34,
    })
    config_path = WORKSPACE / "config/runtime.json"
    cfg = json.loads(config_path.read_text()) | {"_config_path": str(config_path)}
    mapping = ArmMapping.from_config(cfg)
    root = tmp_path / "recording"
    dataset = open_record_dataset(
        root=root, repo_id="local/arm_test", fps=30, features=arm_dataset_features(cameras) | timing_features(AlignmentLimits.from_config(cfg)),
        robot_type=robot.name, resume=False,
    )
    def capture(**phase):
        with monkeypatch.context() as patch:
            clock.patch(patch)
            patch.setattr("lekiwi_recording.time", SimpleNamespace(monotonic=clock.read, sleep=clock.end_sleep))
            record_loop(
                robot=robot, leader=leader, mapping=mapping, controls=controls,
                fps=30, control_hz=60, single_task="Move an object", **phase,
            )
    try:
        if drop_observations:
            with pytest.raises(RuntimeError, match="(observation|sample)"):
                record_episodes(dataset, controls, capture, total=1, episode_time_s=1.0, reset_time_s=1.0)
        else:
            record_episodes(dataset, controls, capture, total=1, episode_time_s=1.0, reset_time_s=1.0)
    finally:
        dataset.finalize()

    episode_frames = 3 if drop_observations else 29 if reuse_wrist else 30
    assert dataset.meta.total_episodes == 1
    assert dataset.meta.total_frames == episode_frames
    assert sent[0][0] >= 100.008, "the queued pre-take packet cannot authorize motion"
    assert sent[-1][1] == BASE_STOP
    if not drop_observations:
        assert len(sent) - 1 == 60
    assert all(action["x.vel"] == 0.1 and len(action) == 9 for _, action in sent[:-1])
    np.testing.assert_allclose(
        dataset[0]["action"].tolist(), [11.23, 23.38, 24.51, 46.07, -116.92, 44.0], atol=0.001,
    )
    source_indices = list(range(1, 4 if drop_observations else 31))
    if reuse_wrist:
        source_indices.remove(3)
    assert [float(dataset[i]["observation.state"][0]) for i in range(episode_frames)] == source_indices
    from audit_alignment import audit_alignment

    assert audit_alignment(root)["frames"] == episode_frames
    metadata = json.loads((root / "meta/info.json").read_text())
    assert metadata["codebase_version"] == "v3.0"
    assert metadata["fps"] == 30
    assert set(dataset.meta.video_keys) == {"observation.images.front", "observation.images.wrist"}
    for name in dataset.meta.video_keys:
        assert metadata["features"][name]["info"]["video.codec"] == "h264"
        assert tuple(dataset[0][name].shape) == (3, 16, 16)


@pytest.mark.parametrize("stop_at,home", [
    ("inference", False), ("serialize", False), ("dispatch", True),
    ("before_run", True), ("stale_observation", True),
])
def test_saved_act_cancellation_base_stop_and_zero_base_homing(monkeypatch, stop_at, home):
    path = os.environ.get("LEKIWI_POLICY_CHECKPOINT")
    if not path:
        pytest.skip("Set LEKIWI_POLICY_CHECKPOINT to a local saved six-joint ACT checkpoint")
    import torch

    from arm_policy import run_policy_with_keyboard
    from lerobot.configs import PreTrainedConfig
    from lerobot.inference import SyncInferenceConfig
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.robots.lekiwi import LeKiwiClient, LeKiwiClientConfig
    from lerobot.rollout import BaseStrategyConfig, RolloutConfig, build_rollout_context
    from lerobot.rollout.strategies import BaseStrategy
    from lerobot.utils.errors import DeviceNotConnectedError
    from start_host import camera_configs

    cfg = json.loads((WORKSPACE / "config/runtime.json").read_text())
    cameras = camera_configs(cfg)
    jpegs = [jpeg(camera, 40) for camera in cameras.values()]
    clock = Clock()
    clock.patch(monkeypatch)
    monkeypatch.setattr("lerobot.rollout.strategies.core.precise_sleep", clock.end_sleep)
    policy = PreTrainedConfig.from_pretrained(Path(path))
    policy.pretrained_path = Path(path)
    policy.device = "cpu"
    shutdown = Event()
    sent = []
    dispatch_key = None
    reads = 0
    select_action = ACTPolicy.select_action
    encode_json = json.dumps

    class Wire:
        def send_string(self, message, **kwargs):
            command = json.loads(message)["action"]
            sent.append((shutdown.is_set(), command))
            if stop_at == "dispatch" and len(sent) == 1:
                shutdown.set()

        def close(self, linger=0):
            pass

    def connect(client):
        client.zmq_cmd_socket = Wire()
        client._is_connected = True

    def receive(client):
        nonlocal reads
        observed_pan = 1.0 if reads == 0 else 2.0
        observed_wrist = -179.0 if reads == 0 else 179.0
        reads += 1
        clock.now += 0.00001
        return packet(cameras, jpegs, clock.now, **{
            "arm_shoulder_pan.pos": observed_pan, "arm_wrist_roll.pos": observed_wrist,
        })

    def select(model, batch):
        action = select_action(model, batch)
        if stop_at == "inference":
            dispatch_key("Q")
        elif stop_at == "stale_observation" and len(sent) == 1:
            clock.now += 0.6
        return action

    def encode(value, *args, **kwargs):
        result = encode_json(value, *args, **kwargs)
        if stop_at == "serialize" and isinstance(value, dict) and isinstance(value.get("action"), dict):
            if "arm_shoulder_pan.pos" in value["action"]:
                dispatch_key("esc")
        return result

    def listener(callback, **kwargs):
        nonlocal dispatch_key
        dispatch_key = callback
        if stop_at == "before_run":
            callback("esc")

    class Keyboard:
        is_connected = False

        def connect(self):
            self.is_connected = True

        def disconnect(self):
            self.is_connected = False

        def get_action(self):
            return {"w": None}

    monkeypatch.setattr(LeKiwiClient, "connect", connect)
    monkeypatch.setattr(LeKiwiClient, "_poll_and_get_latest_message", receive)
    monkeypatch.setattr(ACTPolicy, "select_action", select)
    monkeypatch.setattr(json, "dumps", encode)
    rollout = RolloutConfig(
        robot=LeKiwiClientConfig(remote_ip="unused", cameras=cameras, arm_only=True),
        policy=policy, strategy=BaseStrategyConfig(), inference=SyncInferenceConfig(),
        fps=30, device="cpu", duration=1, task="Move", display_data=False, return_to_initial_position=home,
    )
    previous_threads = torch.get_num_threads()
    torch.set_num_threads(2)
    try:
        context = build_rollout_context(rollout, shutdown)
        context.hardware.circular_position_keys = frozenset({"arm_wrist_roll.pos"})
        def run():
            run_policy_with_keyboard(
                context, BaseStrategy(rollout.strategy), shutdown, keyboard_factory=Keyboard, listener_factory=listener,
            )
        if stop_at == "stale_observation":
            with pytest.raises(DeviceNotConnectedError, match="stale feedback"):
                run()
        else:
            run()
    finally:
        torch.set_num_threads(previous_threads)
    assert not context.hardware.robot_wrapper.inner.is_connected
    if stop_at == "stale_observation":
        assert context.hardware.robot_wrapper.hardware_failure
        assert len(sent) == 2
        assert sent[0][1]["x.vel"] == pytest.approx(0.1)
        assert sent[1] == (True, BASE_STOP)
        return

    assert context.hardware.robot_wrapper.hardware_failure is None
    if stop_at == "dispatch" and home:
        assert sent[0][0] is False and sent[0][1]["x.vel"] == pytest.approx(0.1)
        assert set(sent[0][1]) == POSITIONS.keys() | BASE_STOP.keys()
        assert sent[1] == (True, BASE_STOP)
        assert len(sent[2:]) == 150
        assert all(stopped and all(action[key] == 0 for key in BASE_STOP) for stopped, action in sent[2:])
        assert sent[-1][1]["arm_shoulder_pan.pos"] == pytest.approx(POSITIONS["arm_shoulder_pan.pos"])
        wrist = [179.0, *(action["arm_wrist_roll.pos"] for _, action in sent[2:])]
        assert all(-180.0 <= angle < 180.0 for angle in wrist)
        assert all((after - before + 180) % 360 - 180 == pytest.approx(2 / 150)
                   for before, after in zip(wrist, wrist[1:]))
        assert wrist[-1] == pytest.approx(-179.0)
    else:
        assert sent == [(True, BASE_STOP)]
        assert context.policy.policy.count_queued_actions() == 0


@pytest.mark.parametrize("interval,kind", [(1/30 + .0001, "jitter"), (1/30 + .0005, "jitter"), (1/27, "slow")])
def test_record_cadence_tolerates_small_drift_but_aborts_a_slow_source(monkeypatch, interval, kind):
    import lekiwi_recording as recording
    from lerobot.robots.lekiwi import timing

    verified_test_clock(monkeypatch)
    clock = Clock()
    clock.patch(monkeypatch)
    monkeypatch.setattr(recording, "time", SimpleNamespace(monotonic=clock.read, sleep=clock.end_sleep))
    sources = []
    schedule = [100.007 + index * interval + (index % 2) * .002 for index in range(-1, 751)]

    class Robot:
        config = SimpleNamespace(observation_timeout_s=0.5)
        commands = 0

        def get_observation_with_timing(self):
            # The producer's phase differs from the 60 Hz receiver and
            # alternates between two small jitter offsets.
            sampled_at = self.last_observation_at = schedule[bisect_right(schedule, clock.now) - 1]
            observations = timing.observation_timing(
                {"read_start_s": sampled_at, "read_end_s": sampled_at},
                {name: {"retrieve_start_s": sampled_at, "retrieve_end_s": sampled_at} for name in ("front", "wrist")},
            )
            return {}, observations | {"client_ready_at_s": clock.now}

        def send_action(self, action, **kwargs):
            self.commands += 1
            return action

        def send_action_with_timing(self, action, *, sampled_at):
            self.send_action(action)
            return action, timing.action_timing(sampled_at, clock.now, clock.now)

        def stop_base(self):
            pass

    class Dataset:
        features = {}

        def add_frame(self, frame):
            sources.append(robot.last_observation_at)

    robot = Robot()
    controls = recording.RecordControls()
    options = dict(
        robot=robot, leader=SimpleNamespace(get_action=dict),
        mapping=SimpleNamespace(map_action=lambda action: action),
        controls=controls, fps=30, control_hz=60, single_task="Move",
        control_time_s=25, dataset=Dataset(),
    )
    with controls.phase("record"):
        if kind == "slow":
            with pytest.raises(RuntimeError, match="(sample|cadence)"):
                recording.record_loop(**options)
            assert robot.commands < 600
        else:
            recording.record_loop(**options)
            assert 737 <= len(sources) <= 750
            assert robot.commands == 1500
    assert all(after > before for before, after in zip(sources, sources[1:]))
