"""Verify saved time pairs and the recording/training checks against native data."""

from types import SimpleNamespace

import numpy as np
import pytest

from test_arm_runtime_wire import WORKSPACE


CLOCK = "208d079a-c2dc-4234-87ad-87b612b56a35"


@pytest.fixture(autouse=True)
def runtime_imports(monkeypatch):
    monkeypatch.syspath_prepend(str(WORKSPACE / "runtime"))


def _frame():
    return {
        "observation.state": np.zeros(6, dtype=np.float32),
        "action": np.ones(6, dtype=np.float32),
        "observation.images.front": np.zeros((16, 16, 3), dtype=np.uint8),
        "observation.images.wrist": np.ones((16, 16, 3), dtype=np.uint8),
        "task": "Move a block",
    }


def _pair():
    from recording_timing import AlignmentLimits, paired_timing, timing_frame

    observation = {
        "version": 1, "clock_domain": CLOCK, "clock_kind": "linux_boot_id",
        "arm": {"read_start_s": 99.986, "read_end_s": 99.991},
        "cameras": {
            "front": {"retrieve_start_s": 99.973, "retrieve_end_s": 99.984},
            "wrist": {"retrieve_start_s": 99.980, "retrieve_end_s": 99.989},
        },
        "client_ready_at_s": 99.999,
    }
    submit = {
        "version": 1, "clock_domain": CLOCK, "clock_kind": "linux_boot_id",
        "command_sampled_at_s": 100.0, "submit_start_s": 100.002, "submit_end_s": 100.003,
    }
    limits = AlignmentLimits.from_config({"fps": 30, "control_hz": 60})
    return limits, timing_frame(paired_timing(observation, 100.0, 100.001, submit, limits))


def _dataset(root, *, timed, frames=1, extra_feature=False, distinct_tasks=False):
    from lekiwi_recording import arm_dataset_features
    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.datasets import LeRobotDataset
    from recording_timing import timing_features

    cameras = {name: SimpleNamespace(height=16, width=16) for name in ("front", "wrist")}
    limits, row = _pair()
    features = arm_dataset_features(cameras)
    if timed:
        features |= timing_features(limits)
    extra = {}
    if extra_feature:
        features["observation.extra"] = {"dtype": "float32", "shape": (1,), "names": None}
        extra["observation.extra"] = np.array([0.0], dtype=np.float32)
    dataset = LeRobotDataset.create(
        repo_id="local/alignment", root=root, fps=30, features=features,
        use_videos=True, video_backend="pyav", rgb_encoder=RGBEncoderConfig(vcodec="h264"),
    )
    for index in range(frames):
        delta_ns = round(index / 30 * 1e9)
        timing = {name: value + delta_ns if name.endswith("_ns") else value for name, value in row.items()}
        frame = _frame()
        if distinct_tasks:
            frame["task"] = f"Move block {index}"
        dataset.add_frame(frame | extra | (timing if timed else {}))
    dataset.save_episode(parallel_encoding=False)
    dataset.finalize()
    return features


def test_native_parquet_audit_detects_future_camera_and_missing_columns(tmp_path):
    import pyarrow as pa
    import pyarrow.parquet as pq
    from audit_alignment import audit_alignment

    root = tmp_path / "data"
    _dataset(root, timed=True)
    report = audit_alignment(root)
    assert report["status"] == "aligned"
    assert report["frames"] == report["episodes"] == 1

    shard = next((root / "data").glob("*/*.parquet"))
    original = pq.read_table(shard)
    field = "timing.front_end_ns"
    pq.write_table(original.set_column(original.schema.get_field_index(field), field, pa.array([100_001_000_000])), shard)
    with pytest.raises(ValueError, match="future|causal|client ready"):
        audit_alignment(root)
    pq.write_table(original.drop([field]), shard)
    with pytest.raises(ValueError, match="schema|column"):
        audit_alignment(root, allow_legacy_untimed=True)


def test_legacy_dataset_remains_readable_but_requires_training_opt_in_and_cannot_resume(tmp_path):
    from audit_alignment import audit_alignment
    from lekiwi_recording import open_record_dataset

    root = tmp_path / "data"
    features = _dataset(root, timed=False)
    info = root / "meta/info.json"
    before = info.read_bytes()
    with pytest.raises(ValueError, match="legacy|timing"):
        audit_alignment(root)
    assert audit_alignment(root, allow_legacy_untimed=True)["status"] == "legacy_untimed"
    with pytest.raises(ValueError, match="legacy|timing"):
        open_record_dataset(root=root, repo_id="local/alignment", fps=30, features=features, robot_type="lekiwi", resume=True)
    assert info.read_bytes() == before


def test_actual_int64_timing_columns_are_excluded_from_act_features(tmp_path):
    from lerobot.datasets import LeRobotDataset
    from lerobot.utils.feature_utils import dataset_to_policy_features

    root = tmp_path / "data"
    _dataset(root, timed=True)
    ds = LeRobotDataset("local/alignment", root=root, video_backend="pyav", delta_timestamps={"action": [0.0, 1 / 30]})
    assert set(dataset_to_policy_features(ds.features)) == {
        "action", "observation.state", "observation.images.front", "observation.images.wrist",
    }
    frame = ds[0]
    assert int(frame["timing.decision_ns"]) == 100_000_000_000
    assert frame["timing.clock_domain"] == CLOCK
    assert tuple(frame["action"].shape) == (2, 6)
    assert bool(frame["action_is_pad"][1])
    assert tuple(frame["observation.images.front"].shape) == (3, 16, 16)


def test_timed_resume_accepts_empty_and_rejects_partially_saved_data(tmp_path):
    import pyarrow.parquet as pq
    from lekiwi_recording import open_record_dataset

    root = tmp_path / "timed"
    features = _dataset(root, timed=True)
    options = dict(repo_id="local/alignment", fps=30, features=features, robot_type="lekiwi")
    empty = tmp_path / "empty"
    open_record_dataset(root=empty, resume=False, **options).finalize()
    open_record_dataset(root=empty, resume=True, **options).finalize()
    shard = next((root / "data").glob("*/*.parquet"))
    pq.write_table(pq.read_table(shard).drop(["timing.front_end_ns"]), shard)
    before = shard.read_bytes()
    with pytest.raises(ValueError, match="timing columns"):
        open_record_dataset(root=root, resume=True, **options)
    assert shard.read_bytes() == before


@pytest.mark.parametrize("timed", [False, True])
def test_training_preflight_blocks_unverified_rows_before_native_training(tmp_path, monkeypatch, capsys, timed):
    import json
    import sys
    import pyarrow.parquet as pq
    import train_act

    root = tmp_path / "data"
    _dataset(root, timed=timed)
    cfg = tmp_path / "runtime.json"
    cfg.write_text(json.dumps({"fps": 30}))
    cameras = {name: SimpleNamespace(height=16, width=16) for name in ("front", "wrist")}
    monkeypatch.setattr("start_host.camera_configs", lambda _: cameras)
    monkeypatch.setattr(sys, "argv", [])
    called = []
    monkeypatch.setattr(train_act.runpy, "run_module", lambda name, **_: called.append(name))
    if timed:
        shard = next((root / "data").glob("*/*.parquet"))
        pq.write_table(pq.read_table(shard).drop(["timing.front_end_ns"]), shard)
        with pytest.raises(ValueError, match="timing columns"):
            train_act._train(cfg, root, [], allow_legacy_untimed=True)
        assert called == []
    else:
        with pytest.raises(ValueError, match="Legacy"):
            train_act._train(cfg, root, [])
        assert called == []
        train_act._train(cfg, root, [], allow_legacy_untimed=True)
        assert called == [train_act.TRAINER]
        assert "without verifiable source timing" in capsys.readouterr().err



def test_offline_audit_rejects_reused_wrist_even_when_state_and_front_progress(tmp_path):
    import pyarrow as pa
    import pyarrow.parquet as pq
    from audit_alignment import audit_alignment

    root = tmp_path / "data"
    _dataset(root, timed=True, frames=2)
    assert audit_alignment(root)["frames"] == 2
    shard = next((root / "data").glob("*/*.parquet"))
    table = pq.read_table(shard)
    for name in ("timing.wrist_start_ns", "timing.wrist_end_ns"):
        repeated = table[name][0].as_py()
        table = table.set_column(table.schema.get_field_index(name), name, pa.array([repeated, repeated]))
    pq.write_table(table, shard)
    with pytest.raises(ValueError, match="duplicate observation source"):
        audit_alignment(root)


@pytest.mark.parametrize("column,bad_index", [("chunk_index", 1), ("file_index", 0)])
def test_audit_rejects_episode_metadata_pointer_to_another_shard(tmp_path, column, bad_index):
    import pyarrow as pa
    import pyarrow.parquet as pq
    from audit_alignment import audit_alignment
    from lekiwi_recording import open_record_dataset

    root = tmp_path / "data"
    features = _dataset(root, timed=True)
    options = dict(repo_id="local/alignment", fps=30, features=features, robot_type="lekiwi")
    writer = open_record_dataset(root=root, resume=True, **options)
    _, row = _pair()
    try:
        writer.add_frame(_frame() | row)
        writer.save_episode(parallel_encoding=False)
    finally:
        writer.finalize()
    assert audit_alignment(root)["episodes"] == 2

    shard = root / "meta/episodes/chunk-000/file-001.parquet"
    field = f"meta/episodes/{column}"
    table = pq.read_table(shard)
    original_field = table.schema.field(field)
    changed = table.set_column(
        table.schema.get_field_index(field), original_field, pa.array([bad_index], type=original_field.type),
    )
    pq.write_table(changed, shard)
    before = shard.read_bytes()
    with pytest.raises(ValueError, match="Episode metadata.*shard"):
        audit_alignment(root)
    with pytest.raises(ValueError, match="Episode metadata.*shard"):
        open_record_dataset(root=root, resume=True, **options)
    assert shard.read_bytes() == before


@pytest.mark.parametrize("directory", ["data", "videos/observation.images.wrist"])
def test_audit_rejects_gap_in_native_append_shards(tmp_path, directory):
    import pyarrow as pa
    import pyarrow.parquet as pq
    from audit_alignment import audit_alignment
    from lekiwi_recording import open_record_dataset

    root = tmp_path / "data"
    features = _dataset(root, timed=True)
    writer = open_record_dataset(
        root=root, resume=True, repo_id="local/alignment", fps=30, features=features, robot_type="lekiwi",
    )
    _, row = _pair()
    try:
        writer.add_frame(_frame() | row)
        writer.save_episode(parallel_encoding=False)
    finally:
        writer.finalize()
    assert audit_alignment(root)["episodes"] == 2

    shard = next((root / directory).glob("*/file-001.*"))
    shard.rename(shard.with_name(f"file-002{shard.suffix}"))
    metadata = root / "meta/episodes/chunk-000/file-001.parquet"
    table = pq.read_table(metadata)
    field = table.schema.field(f"{directory}/file_index")
    changed = table.set_column(table.schema.get_field_index(field.name), field, pa.array([2], type=field.type))
    pq.write_table(changed, metadata)
    with pytest.raises(ValueError, match="shard.*append order"):
        audit_alignment(root)


@pytest.mark.parametrize("corruption,pattern", [
    ("orphan_video", "video.*shards.*episode metadata"),
    ("empty_video", "camera video is empty"),
    ("empty_metadata_shard", "Episode metadata.*empty.*shard"),
])
def test_audit_rejects_uncommitted_or_empty_native_storage(tmp_path, corruption, pattern):
    from shutil import copyfile

    import pyarrow.parquet as pq
    from audit_alignment import audit_alignment

    root = tmp_path / "data"
    _dataset(root, timed=True)
    assert audit_alignment(root)["episodes"] == 1

    video = next((root / "videos").glob("*/*/file-000.mp4"))
    if corruption == "orphan_video":
        copyfile(video, video.with_name("file-001.mp4"))
    elif corruption == "empty_video":
        video.write_bytes(b"")
    else:
        shard = root / "meta/episodes/chunk-000/file-000.parquet"
        pq.write_table(pq.read_table(shard).slice(0, 0), shard.with_name("file-001.parquet"))
    with pytest.raises(ValueError, match=pattern):
        audit_alignment(root)



def test_resume_rejects_features_missing_from_the_recording_worker(tmp_path):
    from audit_alignment import audit_alignment
    from lekiwi_recording import load_compatible_dataset_info, open_record_dataset

    root = tmp_path / "data"
    features = _dataset(root, timed=True, extra_feature=True)
    assert audit_alignment(root)["episodes"] == 1
    recording_features = {key: value for key, value in features.items() if key != "observation.extra"}
    training_features = {key: value for key, value in recording_features.items() if not key.startswith("timing.")}
    assert load_compatible_dataset_info(root, training_features, 30).total_episodes == 1
    with pytest.raises(ValueError, match="recording features.*observation.extra"):
        open_record_dataset(
            root=root, resume=True, repo_id="local/alignment", fps=30, features=recording_features, robot_type="lekiwi",
        )


@pytest.mark.parametrize("column,corruption", [
    ("action", "width"),
    ("observation.state", "null"),
    ("index", "type"),
    ("task_index", "unknown"),
])
def test_legacy_opt_in_requires_physical_frame_columns_to_be_valid(tmp_path, column, corruption):
    import pyarrow as pa
    import pyarrow.parquet as pq
    from audit_alignment import audit_alignment

    root = tmp_path / "data"
    _dataset(root, timed=False)
    assert audit_alignment(root, allow_legacy_untimed=True)["status"] == "legacy_untimed"
    shard = next((root / "data").glob("*/*.parquet"))
    table = pq.read_table(shard)
    if corruption == "width":
        replacement = pa.array([[0.0] * 5], type=pa.list_(pa.float32(), 5))
    elif corruption == "null":
        replacement = pa.array([[None, 0.0, 0.0, 0.0, 0.0, 0.0]], type=table.schema.field(column).type)
    elif corruption == "type":
        replacement = pa.array([0], type=pa.int32())
    else:
        replacement = pa.array([1], type=pa.int64())
    pq.write_table(table.set_column(table.schema.get_field_index(column), column, replacement), shard)
    with pytest.raises(ValueError, match=column):
        audit_alignment(root, allow_legacy_untimed=True)


@pytest.mark.parametrize("problem,pattern", [
    ("missing_tasks", "tasks.parquet"),
    ("bad_tasks_table", "tasks table"),
    ("missing_stats", "stats.json"),
    ("empty_stats", "stats.json"),
])
def test_nonempty_dataset_audit_requires_local_training_metadata(tmp_path, problem, pattern):
    import pyarrow.parquet as pq
    from audit_alignment import audit_alignment

    root = tmp_path / "data"
    _dataset(root, timed=True)
    assert audit_alignment(root)["episodes"] == 1
    tasks = root / "meta/tasks.parquet"
    stats = root / "meta/stats.json"
    if problem == "missing_tasks":
        tasks.unlink()
    elif problem == "bad_tasks_table":
        pq.write_table(pq.read_table(tasks).drop(["task_index"]), tasks)
    elif problem == "missing_stats":
        stats.unlink()
    else:
        stats.write_text("{}")
    with pytest.raises(ValueError, match=pattern):
        audit_alignment(root)


def test_audit_cli_selects_vendored_lerobot_without_pythonpath(tmp_path, monkeypatch):
    import json
    import subprocess
    import sys

    root = tmp_path / "data"
    _dataset(root, timed=True)
    monkeypatch.delenv("PYTHONPATH", raising=False)
    result = subprocess.run(
        [sys.executable, str(WORKSPACE / "runtime/audit_alignment.py"), str(root), "--json"],
        text=True, capture_output=True, check=True,
    )
    assert json.loads(result.stdout)["status"] == "aligned"



def test_audit_rejects_tasks_rows_out_of_native_lookup_order(tmp_path):
    import pyarrow as pa
    import pyarrow.parquet as pq
    from audit_alignment import audit_alignment

    root = tmp_path / "data"
    _dataset(root, timed=True, frames=2, distinct_tasks=True)
    assert audit_alignment(root)["frames"] == 2
    tasks = root / "meta/tasks.parquet"
    pq.write_table(pq.read_table(tasks).take(pa.array([1, 0])), tasks)
    with pytest.raises(ValueError, match="tasks table.*task indices"):
        audit_alignment(root)
