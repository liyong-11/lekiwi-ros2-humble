"""Verify native LeRobot recording timing from local metadata and Parquet rows."""

import argparse
import json
import math
from pathlib import Path
import sys

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "lerobot-lekiwi-act/src"))

from lekiwi_recording import validate_arm_dataset_features
from recording_timing import (
    CAMERAS,
    CLOCK_FIELD,
    DECISION_FIELD,
    NS_PER_SECOND,
    TIMING_FIELDS,
    cadence_fell_short,
    timing_schema,
    validate_pair,
    validate_pair_progress,
)


ROW_COLUMNS = ("index", "episode_index", "frame_index", "timestamp", "task_index")
ARM_COLUMNS = ("action", "observation.state")
CAMERA_KEYS = {f"observation.images.{name}" for name in CAMERAS}


def _shard_indices(episode, prefix, previous, chunks_size):
    from lerobot.datasets.utils import update_chunk_file_indices

    label = "Episode metadata" if prefix == "meta/episodes" else f"Episode {episode['episode_index']} {prefix}"
    chunk, file = (episode.get(f"{prefix}/{part}_index") for part in ("chunk", "file"))
    if type(chunk) is not int or chunk < 0 or type(file) is not int or not 0 <= file < chunks_size:
        raise ValueError(f"{label} has invalid shard indices")
    current = (chunk, file)
    if current != previous:
        expected = (0, 0) if previous is None else update_chunk_file_indices(*previous, chunks_size)
        if current != expected:
            raise ValueError(f"{label} shard {current} is out of append order; expected {expected}")
    return current


def _episode_rows(root, info):
    from lerobot.datasets.utils import DEFAULT_DATA_PATH, DEFAULT_EPISODES_PATH, DEFAULT_VIDEO_PATH
    from pyarrow.parquet import ParquetFile

    if info.storage_format is not None or info.data_path != DEFAULT_DATA_PATH or info.video_path != DEFAULT_VIDEO_PATH:
        raise ValueError("Expected native LeRobot v3.0 Parquet and MP4 paths")
    if type(info.chunks_size) is not int or info.chunks_size < 1:
        raise ValueError("Dataset shard count per chunk must be a positive integer")
    columns = [
        "episode_index", "dataset_from_index", "dataset_to_index", "length",
        "data/chunk_index", "data/file_index", "meta/episodes/chunk_index", "meta/episodes/file_index",
    ]
    for camera in sorted(CAMERA_KEYS):
        columns.extend(f"videos/{camera}/{name}" for name in ("chunk_index", "file_index", "from_timestamp", "to_timestamp"))
    episodes = []
    previous = None
    for shard in sorted(root.glob("meta/episodes/*/*.parquet")):
        parquet = ParquetFile(shard)
        if not set(columns) <= set(parquet.schema_arrow.names):
            raise ValueError(f"Episode metadata has missing columns in shard {shard.relative_to(root)}")
        if parquet.metadata.num_rows == 0:
            raise ValueError(f"Episode metadata has an empty shard: {shard.relative_to(root)}")
        for batch in parquet.iter_batches(columns=columns):
            for episode in batch.to_pylist():
                previous = _shard_indices(episode, "meta/episodes", previous, info.chunks_size)
                expected = root / DEFAULT_EPISODES_PATH.format(chunk_index=previous[0], file_index=previous[1])
                if shard != expected:
                    raise ValueError(f"Episode metadata points to {expected.relative_to(root)} from shard {shard.relative_to(root)}")
                episodes.append(episode)
    if len(episodes) != info.total_episodes:
        raise ValueError("Episode metadata count disagrees with meta/info.json")
    return episodes


def _verify_episode_files(root, info, episodes):
    videos = {}
    rows = {}
    next_index = 0
    last_data_shard = None
    last_video_shards = {}
    for index, episode in enumerate(episodes):
        length = episode["length"]
        if (
            episode["episode_index"] != index
            or type(length) is not int
            or length <= 0
            or episode["dataset_from_index"] != next_index
            or episode["dataset_to_index"] != next_index + length
        ):
            raise ValueError(f"Episode {index} has a missing or invalid row range")
        next_index += length
        last_data_shard = _shard_indices(episode, "data", last_data_shard, info.chunks_size)
        chunk, file = last_data_shard
        data_path = root / info.data_path.format(chunk_index=chunk, file_index=file)
        rows.setdefault(data_path, []).append(episode)
        for camera in sorted(CAMERA_KEYS):
            prefix = f"videos/{camera}"
            chunk, file = last_video_shards[camera] = _shard_indices(
                episode, prefix, last_video_shards.get(camera), info.chunks_size,
            )
            video = root / info.video_path.format(video_key=camera, chunk_index=chunk, file_index=file)
            start, end = episode[f"{prefix}/from_timestamp"], episode[f"{prefix}/to_timestamp"]
            prior_end = videos.get(video, 0.0)
            if (
                not isinstance(start, (int, float))
                or not isinstance(end, (int, float))
                or not math.isfinite(start)
                or not math.isfinite(end)
                or not math.isclose(start, prior_end, rel_tol=0, abs_tol=0.002)
                or end <= start
                or not math.isclose(end - start, length / info.fps, rel_tol=0, abs_tol=0.002)
            ):
                raise ValueError(f"Episode {index} has an invalid video timestamp range for {camera}")
            if video not in videos:
                if not video.is_file():
                    raise ValueError(f"Episode {index} camera video is missing: {video.relative_to(root)}")
                if video.stat().st_size == 0:
                    raise ValueError(f"Episode {index} camera video is empty: {video.relative_to(root)}")
            videos[video] = end
    if next_index != info.total_frames:
        raise ValueError("Episode frame counts disagree with meta/info.json")
    if set(rows) != set(root.glob("data/*/*.parquet")):
        raise ValueError("Saved data Parquet shards disagree with episode metadata")
    if set(videos) != set(root.glob("videos/*/*/*.mp4")):
        raise ValueError("Saved camera video shards disagree with episode metadata")
    return rows


def _load_local_training_metadata(root, info):
    from lerobot.datasets.io_utils import load_tasks
    from lerobot.datasets.utils import DEFAULT_TASKS_PATH, STATS_PATH

    tasks_path = root / DEFAULT_TASKS_PATH
    try:
        tasks = load_tasks(root)
    except (OSError, ValueError, TypeError) as error:
        raise ValueError(f"Cannot read local {tasks_path.relative_to(root)}: {error}") from error
    if len(tasks) != info.total_tasks or len(tasks) == 0 or list(tasks.columns) != ["task_index"]:
        raise ValueError("Local tasks table has invalid rows or columns")
    if not tasks.index.is_unique or any(not isinstance(task, str) for task in tasks.index):
        raise ValueError("Local tasks table must contain unique task names")
    indices = tasks["task_index"].tolist()
    # The native reader looks up task names by row position.
    if any(type(index) is not int for index in indices) or indices != list(range(len(tasks))):
        raise ValueError("Local tasks table contains invalid task indices")

    stats_path = root / STATS_PATH
    try:
        stats = json.loads(stats_path.read_text())
    except (OSError, ValueError) as error:
        raise ValueError(f"Cannot read local {stats_path.relative_to(root)}: {error}") from error
    if not isinstance(stats, dict) or not stats:
        raise ValueError(f"Local {stats_path.relative_to(root)} must contain saved statistics")
    return len(tasks)


def _expected_frame_schema(info, limits):
    from lerobot.datasets.feature_utils import get_hf_features_from_features
    from lerobot.utils.constants import DEFAULT_FEATURES

    expected = {}
    for name in ROW_COLUMNS:
        feature = info.features.get(name, {})
        default = DEFAULT_FEATURES[name]
        if feature.get("dtype") != default["dtype"] or tuple(feature.get("shape", ())) != default["shape"]:
            raise ValueError(f"Dataset has invalid native frame feature {name}")
        expected[name] = default
    expected.update({name: info.features[name] for name in ARM_COLUMNS})
    if limits is not None:
        expected.update({name: info.features[name] for name in (*TIMING_FIELDS, CLOCK_FIELD)})
    return get_hf_features_from_features(expected).arrow_schema


def _frame_rows(parquet, columns, shard):
    import pyarrow.compute as pc

    scalar_columns = [name for name in columns if name not in ARM_COLUMNS]
    for batch in parquet.iter_batches(columns=columns):
        for name in ARM_COLUMNS:
            array = batch[name]
            if array.null_count or pc.list_flatten(array).null_count:
                raise ValueError(f"Parquet frame column {name} contains null values in {shard.name}")
        yield from batch.select(scalar_columns).to_pylist()


def _verify_shard(shard, episodes, info, limits, report, expected, task_count):
    import numpy as np
    from pyarrow.parquet import ParquetFile

    parquet = ParquetFile(shard)
    schema = parquet.schema_arrow
    expected_timing = {name for name in expected.names if name.startswith("timing.")}
    discovered = {name for name in schema.names if name.startswith("timing.")}
    if discovered != expected_timing or len(schema.names) != len(set(schema.names)):
        raise ValueError(f"Parquet timing columns disagree with metadata in {shard.name}")
    missing = set(expected.names) - set(schema.names)
    if missing:
        raise ValueError(f"Parquet data has missing native frame columns in {shard.name}: {sorted(missing)}")
    for field in expected:
        actual = schema.field(field.name)
        if actual.type != field.type:
            raise ValueError(
                f"Parquet frame column {field.name} has type {actual.type}, expected {field.type} in {shard.name}"
            )
    rows = iter(_frame_rows(parquet, expected.names, shard))
    for episode in episodes:
        index = episode["episode_index"]
        first_decision = previous = None
        for frame_index in range(episode["length"]):
            row = next(rows, None)
            try:
                if (
                    row is None
                    or row["episode_index"] != index
                    or row["frame_index"] != frame_index
                    or row["index"] != episode["dataset_from_index"] + frame_index
                    or row["timestamp"] != float(np.float32(frame_index / info.fps))
                ):
                    raise ValueError("Native frame index or timestamp does not match the episode")
                task_index = row["task_index"]
                if type(task_index) is not int or not 0 <= task_index < task_count:
                    raise ValueError("Native task_index does not reference a saved task")
                if limits is not None:
                    skew, age, dispatch = validate_pair(row, limits)
                    decision = row[DECISION_FIELD]
                    if previous is None:
                        first_decision = decision
                    else:
                        validate_pair_progress(previous, row, limits)
                    if cadence_fell_short((decision - first_decision) / NS_PER_SECOND, frame_index + 1, info.fps):
                        raise ValueError("Paired frame cadence is below the recording tolerance")
                    for name, value in (("max_skew_ns", skew), ("max_age_ns", age), ("max_dispatch_ns", dispatch)):
                        report[name] = max(report[name], value)
                    previous = row
            except ValueError as error:
                raise ValueError(f"Episode {index}, frame {frame_index}: {error}") from error
    if next(rows, None) is not None:
        raise ValueError(f"Parquet shard contains rows outside episode metadata: {shard.name}")


def audit_alignment(root, *, info=None, allow_legacy_untimed=False, allow_empty=False):
    """Read committed timing rows and native indexes without decoding images or mutating the dataset."""
    from lerobot.datasets.io_utils import load_info

    root = Path(root)
    if info is None:
        info = load_info(root)
    if info.codebase_version != "v3.0":
        raise ValueError("Expected a local LeRobot v3.0 dataset")
    validate_arm_dataset_features(info.features)
    if {name for name in info.features if name.startswith("observation.images.")} != CAMERA_KEYS or any(
        info.features[name].get("dtype") != "video" for name in CAMERA_KEYS
    ):
        raise ValueError("Alignment audit requires native front and wrist videos")
    limits = timing_schema(info.features, info.fps)
    episodes = _episode_rows(root, info)
    shards = _verify_episode_files(root, info, episodes)
    if not allow_empty and not episodes:
        raise ValueError("Alignment audit requires at least one saved episode")
    report = {
        "status": "aligned" if limits is not None else "legacy_untimed",
        "episodes": info.total_episodes,
        "frames": info.total_frames,
        "fps": info.fps,
    }
    if limits is not None:
        properties = info.features[DECISION_FIELD]["info"]
        report.update(
            schema_version=properties["schema_version"],
            clock_kind=properties["clock_kind"],
            limits_ns={key: properties[key] for key in ("max_skew_ns", "max_age_ns", "max_dispatch_ns")},
            max_skew_ns=0,
            max_age_ns=0,
            max_dispatch_ns=0,
        )
    if episodes:
        task_count = _load_local_training_metadata(root, info)
        expected = _expected_frame_schema(info, limits)
        for shard, episode_rows in shards.items():
            _verify_shard(shard, episode_rows, info, limits, report, expected, task_count)
    if limits is None and not allow_legacy_untimed:
        raise ValueError("Legacy dataset has no source timing; use a timed dataset or explicitly allow legacy untimed training")
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset_root", type=Path)
    parser.add_argument("--json", action="store_true", help="Print a machine-readable audit result")
    args = parser.parse_args()
    try:
        report = audit_alignment(args.dataset_root)
    except (OSError, ValueError, KeyError, TypeError) as error:
        if args.json:
            print(json.dumps({"status": "invalid", "error": str(error)}, sort_keys=True))
        else:
            print(str(error), file=sys.stderr)
        return 1
    if args.json:
        print(json.dumps(report, sort_keys=True))
    else:
        print(
            f"Aligned {report['frames']} frames in {report['episodes']} episodes at {report['fps']} FPS. "
            f"Maximum skew {report['max_skew_ns'] / 1e6:.3f} ms, "
            f"decision age {report['max_age_ns'] / 1e6:.3f} ms, "
            f"dispatch latency {report['max_dispatch_ns'] / 1e6:.3f} ms."
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
