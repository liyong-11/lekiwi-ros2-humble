"""Offline contracts for the arm-only data and deployment workers."""

import json
import os
from pathlib import Path
import shlex
import subprocess
from threading import Event
from types import SimpleNamespace

import pytest


WORKSPACE = Path(__file__).resolve().parents[3]


@pytest.fixture(autouse=True)
def runtime_imports(monkeypatch):
    monkeypatch.syspath_prepend(str(WORKSPACE / "runtime"))


@pytest.fixture
def take_writer(tmp_path):
    from lerobot.datasets import LeRobotDataset

    keys = [
        "arm_shoulder_pan.pos", "arm_shoulder_lift.pos", "arm_elbow_flex.pos",
        "arm_wrist_flex.pos", "arm_wrist_roll.pos", "arm_gripper.pos",
    ]
    features = {
        name: {"dtype": "float32", "shape": (6,), "names": keys}
        for name in ("action", "observation.state")
    }
    writer = LeRobotDataset.create(
        repo_id="local/test", root=tmp_path / "dataset", features=features, fps=30, use_videos=False,
    )
    try:
        yield writer
    finally:
        writer.finalize()


def append_frame(writer, label):
    import numpy as np
    frame = np.arange(6, dtype=np.float32) + label
    writer.add_frame({"action": frame, "observation.state": frame, "task": "Pick"})


def test_redo_reset_keys_and_last_take_preserve_only_committed_frames(take_writer):
    from lekiwi_recording import RecordControls, record_episodes

    controls = RecordControls()
    phases = iter(("redo", "reset", "empty", "next", "reset", "quit"))

    def capture(*, dataset, control_time_s):
        phase = next(phases)
        if phase == "reset":
            assert dataset is None
            controls.key("r")
            assert not controls.interrupted()
            controls.key("right")
            assert controls.interrupted()
        elif phase != "empty":
            append_frame(dataset, {"redo": 40, "next": 10, "quit": 20}[phase])
            controls.key({"redo": "left", "next": "N", "quit": "Esc"}[phase])

    record_episodes(take_writer, controls, capture, total=2, episode_time_s=2, reset_time_s=1)
    assert list(phases) == []
    assert take_writer.meta.total_episodes == 2
    take_writer.finalize()
    assert [float(take_writer[i]["action"][0]) for i in range(2)] == [10, 20]


def test_read_error_commits_valid_prefix_and_never_resets(take_writer):
    from lekiwi_recording import RecordControls, record_episodes

    def capture(*, dataset, control_time_s):
        assert dataset is take_writer
        append_frame(dataset, 42)
        raise OSError("camera read failed")

    with pytest.raises(OSError, match="camera read failed"):
        record_episodes(take_writer, RecordControls(), capture, total=2, episode_time_s=2, reset_time_s=1)
    assert take_writer.meta.total_episodes == 1
    take_writer.finalize()
    assert float(take_writer[0]["action"][0]) == 42


def test_save_error_is_reported_without_reset_or_retry(take_writer, monkeypatch):
    from lekiwi_recording import RecordControls, record_episodes

    def capture(*, dataset, control_time_s):
        assert dataset is take_writer
        append_frame(dataset, 7)

    attempts = []
    def fail(*, parallel_encoding=True):
        assert parallel_encoding is False, "process-group signals must leave video encoding with the worker"
        attempts.append("save")
        raise OSError("encoder failed")

    monkeypatch.setattr(take_writer, "save_episode", fail)
    with pytest.raises(OSError, match="encoder failed"):
        record_episodes(take_writer, RecordControls(), capture, total=2, episode_time_s=2, reset_time_s=1)
    assert attempts == ["save"]
    assert take_writer.meta.total_episodes == 0


def test_existing_legacy_recording_requires_an_explicit_dataset_choice(take_writer):
    from lekiwi_recording import load_compatible_dataset_info, open_record_dataset

    append_frame(take_writer, 21)
    take_writer.save_episode()
    take_writer.finalize()
    info = load_compatible_dataset_info(take_writer.root, take_writer.features, 30)
    assert info.total_episodes == 1
    with pytest.raises(ValueError, match="Legacy"):
        open_record_dataset(
            root=take_writer.root, repo_id="local/test", fps=30, features=take_writer.features,
            robot_type=take_writer.meta.robot_type, resume=True,
        )
    assert [float(take_writer[i]["action"][0]) for i in range(1)] == [21]

    import task_runner
    cfg = {
        "fps": 30, "episodes": 2, "episode_time_s": 1, "reset_time_s": 1,
        "dataset_root": str(take_writer.root), "task": "Pick",
    }
    with pytest.raises(ValueError, match="resume_recording"):
        task_runner.record(cfg, 5551, 5552)


def test_old_nine_dimensional_metadata_is_read_only_rejected(take_writer):
    from lekiwi_recording import load_compatible_dataset_info

    info_path = take_writer.root / "meta/info.json"
    info = json.loads(info_path.read_text())
    info["features"]["action"]["shape"] = [9]
    info["features"]["action"]["names"] += ["x.vel", "y.vel", "theta.vel"]
    old = json.dumps(info)
    info_path.write_text(old)
    with pytest.raises(ValueError, match="six SO101"):
        load_compatible_dataset_info(take_writer.root, take_writer.features, 30)
    assert info_path.read_text() == old


@pytest.mark.parametrize("bad_feature", ["action", "observation.state", "camera_shape", "camera_key"])
def test_incompatible_act_is_rejected_before_rollout_setup(tmp_path, monkeypatch, bad_feature):
    from lerobot.configs.types import FeatureType, PolicyFeature
    from lerobot.policies.act.configuration_act import ACTConfig
    import lerobot.rollout
    import task_runner

    image_key = "observation.images.wrist"
    inputs = {
        "observation.state": PolicyFeature(FeatureType.STATE, (9 if bad_feature == "observation.state" else 6,)),
        "observation.images.front": PolicyFeature(FeatureType.VISUAL, (3, 480, 640)),
        "observation.images.side" if bad_feature == "camera_key" else image_key:
            PolicyFeature(FeatureType.VISUAL, (3, 480, 640) if bad_feature == "camera_shape" else (3, 640, 480)),
    }
    output = PolicyFeature(FeatureType.ACTION, (9 if bad_feature == "action" else 6,))
    path = tmp_path / "saved_act"
    path.mkdir()
    ACTConfig(input_features=inputs, output_features={"action": output}).save_pretrained(path)

    def unexpected_connect(*args, **kwargs):
        pytest.fail("incompatible ACT reached rollout setup")

    monkeypatch.setattr(lerobot.rollout, "build_rollout_context", unexpected_connect)
    cfg = json.loads((WORKSPACE / "config/runtime.json").read_text())
    cfg.update(policy_path=str(path), policy_device="cpu")
    with pytest.raises(ValueError, match="(shape mismatch|camera names)"):
        task_runner.policy(cfg, 5551, 5552)


def test_shutdown_during_inference_never_reaches_action_dispatch():
    from lerobot.rollout.strategies.core import send_next_action
    from lerobot.utils.action_interpolator import ActionInterpolator
    import torch

    shutdown = Event()
    sent = []
    reset = []

    class Engine:
        control_thread_owns_policy = True

        def reset(self):
            reset.append(True)

    engine = Engine()
    import lerobot.rollout.strategies.core as core
    original = core.next_interpolated_action

    def pull(*args, **kwargs):
        shutdown.set()
        return torch.tensor([42.0])

    ctx = SimpleNamespace(
        runtime=SimpleNamespace(shutdown_event=shutdown),
        hardware=SimpleNamespace(robot_wrapper=SimpleNamespace(send_action=sent.append)),
        policy=SimpleNamespace(inference=engine),
        processors=SimpleNamespace(robot_action_processor=lambda batch: batch[0]),
        data=SimpleNamespace(dataset_features={}, ordered_action_keys=["arm_gripper.pos"]),
    )
    from unittest.mock import patch
    with patch.object(core, "next_interpolated_action", pull), patch.object(
            core, "commit_action", lambda engine, interp, send, **kwargs: send() or True):
        result = send_next_action({}, {}, ctx, ActionInterpolator())
    assert core.next_interpolated_action is original
    assert result is None
    assert sent == []
    assert reset == [True]


def test_training_dry_run_uses_selected_person_and_accepts_overrides(tmp_path):
    config = tmp_path / "person config.json"
    config.write_text(json.dumps({
        "task_python": "/fake path/act/bin/python",
        "dataset_root": str(tmp_path / "data person2"),
        "dataset_repo_id": "local/lekiwi_person2",
        "training_output_root": str(tmp_path / "outputs"),
        "train_job_name": "lekiwi_act",
        "train_device": "cpu",
        "train_steps": 100,
        "train_batch_size": 8,
    }))
    launcher_env = {**os.environ, "TRAIN_LAUNCHER_PYTHON": os.sys.executable}
    launcher_env.pop("TASK_PYTHON", None)
    result = subprocess.run(
        ["bash", str(WORKSPACE / "scripts/train_act.sh"), "--config", str(config),
         "--dry-run", "--steps", "250", "--batch-size", "2"],
        cwd=tmp_path, text=True, capture_output=True,
        env=launcher_env,
    )
    assert result.returncode == 0, result.stderr
    args = shlex.split(result.stdout)
    assert args[:3] == ["/fake path/act/bin/python", "-m", "lerobot.scripts.lerobot_train"]
    assert "--dataset.repo_id=local/lekiwi_person2" in args
    assert f"--dataset.root={tmp_path / 'data person2'}" in args
    assert f"--output_dir={tmp_path / 'outputs/lekiwi_person2/lekiwi_act'}" in args
    assert {"--steps=250", "--batch_size=2", "--policy.device=cpu"} <= set(args)
    assert not (tmp_path / "outputs").exists()


def test_policy_validation_rejects_additional_state_inputs():
    from lerobot.configs.types import FeatureType, PolicyFeature
    from policy_validation import validate_policy_state_action

    config = SimpleNamespace(
        input_features={
            "observation.state": PolicyFeature(FeatureType.STATE, (6,)),
            "observation.environment_state": PolicyFeature(FeatureType.ENV, (1,)),
        },
        output_features={"action": PolicyFeature(FeatureType.ACTION, (6,))},
    )
    with pytest.raises(ValueError, match="observation.environment_state"):
        validate_policy_state_action(config)


def test_training_resume_refuses_a_checkpoint_from_another_person(tmp_path):
    repo_id = "local/lekiwi_person2"
    dataset_path = tmp_path / "person2"
    runtime = tmp_path / "runtime.json"
    runtime.write_text(json.dumps({
        "task_python": os.sys.executable,
        "dataset_root": str(dataset_path),
        "dataset_repo_id": repo_id,
    }))
    checkpoint = tmp_path / "train_config.json"
    checkpoint.write_text(json.dumps({
        "dataset": {"repo_id": "local/lekiwi_person1", "root": str(tmp_path / "person1")},
        "policy": {"type": "act"},
    }))
    command = [
        "bash", str(WORKSPACE / "scripts/train_act.sh"), "--config", str(runtime),
        "--dry-run", "--resume", str(checkpoint), "--policy.optimizer_lr=0.001",
    ]
    mismatch = subprocess.run(command, text=True, capture_output=True)
    assert mismatch.returncode != 0
    assert "different dataset" in mismatch.stderr
    checkpoint.write_text(json.dumps({
        "dataset": {"repo_id": repo_id, "root": str(dataset_path)},
        "policy": {"type": "act"},
    }))
    resumed = subprocess.run(command, text=True, capture_output=True, check=True)
    assert {"--resume=true", f"--config_path={checkpoint}", "--policy.optimizer_lr=0.001"} <= set(
        shlex.split(resumed.stdout)
    )


@pytest.mark.parametrize("keys", [("r", "n"), ("n", "r")])
def test_next_wins_if_next_and_redo_arrive_before_the_same_poll(take_writer, keys):
    from lekiwi_recording import RecordControls, record_episodes

    controls = RecordControls()
    phases = iter(("record",))

    def capture(*, dataset, control_time_s):
        assert next(phases) == "record" and dataset is take_writer
        append_frame(dataset, 24)
        for key in keys:
            controls.key(key)
        assert controls.interrupted()

    record_episodes(take_writer, controls, capture, total=1, episode_time_s=2, reset_time_s=1)
    assert take_writer.meta.total_episodes == 1


def test_redo_before_first_frame_skips_reset_and_retries(take_writer):
    from lekiwi_recording import RecordControls, record_episodes

    controls = RecordControls()
    samples = iter(("waiting", "sample"))

    def capture(*, dataset, control_time_s):
        assert dataset is take_writer, "an empty take must retry without reset movement"
        if next(samples) == "waiting":
            controls.key("r")
            assert controls.interrupted()
        else:
            append_frame(dataset, 1)

    record_episodes(take_writer, controls, capture, total=1, episode_time_s=2, reset_time_s=1)
    assert take_writer.meta.total_episodes == 1


def test_native_resume_keeps_saved_settings_and_rejects_existing_other_output(tmp_path, monkeypatch, capsys):
    from argparse import Namespace
    from lerobot.configs import parser
    from lerobot.configs.train import TrainPipelineConfig
    from lerobot.policies.act.configuration_act import ACTConfig
    from train_act import _command
    import sys

    run = tmp_path / "saved experiment"
    pretrained = run / "checkpoints" / "005000" / "pretrained_model"
    pretrained.mkdir(parents=True)
    checkpoint = pretrained / "train_config.json"
    dataset = tmp_path / "person"
    options = {
        "dataset": {"repo_id": "local/person", "root": str(dataset)},
        "policy": {"type": "act", "device": "cpu"},
        "output_dir": str(run), "job_name": "saved_job", "steps": 6000, "batch_size": 4,
    }
    checkpoint.write_text(json.dumps(options))
    cfg = {
        "dataset_repo_id": "local/person", "dataset_root": str(dataset),
        "training_output_root": str(tmp_path / "different outputs"), "task_python": sys.executable,
        "train_job_name": "default_job", "train_steps": 100000, "train_batch_size": 8, "train_device": "cuda",
    }
    args = Namespace(resume=str(checkpoint), dataset_root=None, repo_id=None, output_dir=None,
                     job_name=None, steps=None, batch_size=None, device=None)

    def parse_native(*passthrough):
        command, _ = _command(cfg, args, passthrough)
        monkeypatch.setattr(sys, "argv", ["trainer", *command[3:]])
        parsed = TrainPipelineConfig.from_pretrained(checkpoint, cli_args=parser.filter_arg("config_path", command[3:]))
        parsed._resolve_resume_checkpoint()
        return parsed

    parsed = parse_native()
    assert isinstance(parsed.policy, ACTConfig)
    assert parsed.output_dir == run
    assert (parsed.job_name, parsed.steps, parsed.batch_size, parsed.policy.device) == ("saved_job", 6000, 4, "cpu")
    assert parsed.checkpoint_path == pretrained.parent

    other = tmp_path / "other existing run"
    other.mkdir()
    # Draccus sees these passthrough tokens. Its parser must reject abbreviated
    # identity selectors instead of resolving them to a launcher-owned flag.
    for abbreviation in (f"--dataset.ro={other}", f"--output_di={other}"):
        with pytest.raises(SystemExit):
            parse_native(abbreviation)
        assert "unrecognized arguments" in capsys.readouterr().err

    args.output_dir = str(other)
    with pytest.raises(ValueError, match="already exists"):
        parse_native()
    args.output_dir = str(tmp_path / "fresh continuation")
    args.steps = 6500
    parsed = parse_native()
    assert parsed.output_dir == Path(args.output_dir)
    assert (parsed.steps, parsed.batch_size) == (6500, 4)


@pytest.mark.parametrize("passthrough", [
    ["--dataset.root=/unvalidated"],
    ["--dataset.repo_id", "local/another_person"],
    ["--output_dir=/existing_run"],
])
def test_train_launcher_rejects_identity_overrides_after_delimiter(tmp_path, passthrough):
    config = tmp_path / "runtime.json"
    config.write_text(json.dumps({
        "task_python": os.sys.executable,
        "dataset_root": str(tmp_path / "person"),
        "dataset_repo_id": "local/person",
    }))
    proc = subprocess.run(
        ["bash", str(WORKSPACE / "scripts/train_act.sh"), "--config", str(config),
         "--dry-run", "--", *passthrough],
        text=True, capture_output=True,
    )
    assert proc.returncode != 0
    assert "launcher" in proc.stderr
    assert not proc.stdout
