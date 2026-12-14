"""Six-axis LeKiwi recording, with separate control and dataset clocks."""

from contextlib import contextmanager
import math
from threading import Lock
import time

from lerobot.utils.constants import ACTION, DEFAULT_FEATURES, OBS_STR
from lerobot.utils.cycle_timer import CycleTimer
from lerobot.utils.errors import ActionDispatchCancelled, DeviceNotConnectedError
from lerobot.utils.feature_utils import build_dataset_frame, hw_to_dataset_features

from recording_timing import (
    AlignmentLimits,
    NS_PER_SECOND,
    PairOutsideTolerance,
    cadence_fell_short,
    observation_before_decision,
    paired_timing,
    sources_advance,
    timing_frame,
    timing_schema,
    validate_pair_progress,
)


ARM_DATASET_KEYS = (
    "arm_shoulder_pan.pos", "arm_shoulder_lift.pos", "arm_elbow_flex.pos",
    "arm_wrist_flex.pos", "arm_wrist_roll.pos", "arm_gripper.pos",
)
SOURCE_EPSILON = 1e-6
TIMER_EPSILON = 1e-9


def arm_dataset_features(cameras):
    arm_features = dict.fromkeys(ARM_DATASET_KEYS, float)
    observations = arm_features | {name: (cam.height, cam.width, 3) for name, cam in cameras.items()}
    return hw_to_dataset_features(arm_features, ACTION) | hw_to_dataset_features(observations, OBS_STR)


def validate_arm_dataset_features(features):
    for name in (ACTION, f"{OBS_STR}.state"):
        feature = features.get(name, {})
        if (
            tuple(feature.get("shape", ())) != (6,)
            or tuple(feature.get("names") or ()) != ARM_DATASET_KEYS
            or feature.get("dtype") != "float32"
        ):
            raise ValueError(
                f"Dataset {name} must contain the six SO101 arm positions in canonical order. "
                "Select a separate arm-only dataset for recording or training."
            )


def load_compatible_dataset_info(root, features, fps):
    from lerobot.datasets.io_utils import load_info

    info = load_info(root)
    validate_arm_dataset_features(info.features)
    expected_timing = timing_schema(features, fps)
    existing_timing = timing_schema(info.features, info.fps)
    if expected_timing is not None:
        if existing_timing is None:
            raise ValueError(
                "Legacy dataset has no source timing and cannot be appended. "
                "Choose a new dataset_root for timed recording."
            )
        if existing_timing != expected_timing:
            raise ValueError("Recording timing limits differ from the saved dataset; use a new dataset_root")
        features = features | DEFAULT_FEATURES
        extra = set(info.features) - set(features)
        if extra:
            raise ValueError(f"Dataset has unsupported recording features: {', '.join(sorted(extra))}")
    if info.codebase_version != "v3.0" or info.fps != fps:
        raise ValueError(f"Expected a local LeRobot v3.0 dataset recorded at {fps} FPS")
    prefix = f"{OBS_STR}.images."
    if {k for k in info.features if k.startswith(prefix)} != {k for k in features if k.startswith(prefix)}:
        raise ValueError("Dataset camera names do not match the runtime cameras")
    for name, expected in features.items():
        actual = info.features.get(name, {})
        if actual.get("dtype") != expected["dtype"] or tuple(actual.get("shape", ())) != tuple(expected["shape"]):
            raise ValueError(f"Dataset feature {name} is incompatible with the runtime schema")
        if name.startswith(prefix):
            codec = (actual.get("info") or {}).get("video.codec")
            if codec not in (None, "h264"):
                raise ValueError(f"Dataset camera {name} uses {codec}; recording resume requires H.264")
    return info


def open_record_dataset(*, root, repo_id, fps, features, robot_type, resume):
    from lerobot.configs.video import RGBEncoderConfig
    from lerobot.datasets import LeRobotDataset

    if timing_schema(features, fps) is None:
        raise ValueError("Recording requires timing features. Legacy datasets cannot be appended.")
    options = dict(
        root=root, repo_id=repo_id, image_writer_threads=4, video_backend="pyav",
        rgb_encoder=RGBEncoderConfig(vcodec="h264"),
    )
    if resume:
        from audit_alignment import audit_alignment

        info = load_compatible_dataset_info(root, features, fps)
        audit_alignment(root, info=info, allow_empty=True)
        return LeRobotDataset.resume(**options)
    return LeRobotDataset.create(
        **options, fps=fps, features=features, robot_type=robot_type, use_videos=True,
    )


def validate_record_rates(fps, control_hz):
    if isinstance(fps, bool) or not isinstance(fps, int) or fps <= 0:
        raise ValueError("fps must be a positive integer")
    if (isinstance(control_hz, bool) or not isinstance(control_hz, (int, float))
            or not math.isfinite(control_hz) or control_hz < fps):
        raise ValueError("control_hz must be finite and at least the dataset fps")


class RecordControls:
    """Assign each N/R press to its current phase. Stop stays latched across phases."""

    def __init__(self):
        self.stop_requested = False
        self._lock = Lock()
        self._phase = None
        self._decision = None
        self._decision_seen = False

    def stop(self, *_):
        # A signal can interrupt the main thread even while it holds _lock.
        self.stop_requested = True

    def key(self, name):
        name = name.lower()
        if name in ("q", "esc"):
            self.stop()
            return
        with self._lock:
            if self._decision_seen or self.stop_requested:
                return
            if self._phase in ("record", "reset") and name in ("n", "right"):
                self._decision = "next"
            elif self._phase == "record" and self._decision is None and name in ("r", "left"):
                self._decision = "discard"

    @contextmanager
    def phase(self, name):
        with self._lock:
            self._phase = name
            self._decision = None
            self._decision_seen = False
        try:
            yield
        finally:
            with self._lock:
                self._phase = None

    def interrupted(self):
        with self._lock:
            if self._decision is not None:
                self._decision_seen = True
            return self.stop_requested or self._decision_seen

    @property
    def discard(self):
        return self._decision == "discard" and not self.stop_requested


def record_episodes(dataset, controls, capture, *, total, episode_time_s, reset_time_s):
    """Persist each complete take or valid prefix before starting another phase."""
    saved = dataset.meta.total_episodes
    while saved < total and not controls.stop_requested:
        print(f"Recording take {saved + 1}/{total} ({saved} saved)", flush=True)
        try:
            with controls.phase("record"):
                capture(dataset=dataset, control_time_s=episode_time_s)
        except BaseException as error:
            try:
                if dataset.has_pending_frames():
                    if controls.discard:
                        dataset.clear_episode_buffer()
                    else:
                        dataset.save_episode(parallel_encoding=False)
            except Exception as cleanup_error:
                error.add_note(f"Pending take cleanup also failed: {cleanup_error}")
            raise
        if not dataset.has_pending_frames():
            continue
        if controls.discard:
            dataset.clear_episode_buffer()
            print("Discarded current unsaved take", flush=True)
        else:
            # The ROS supervisor signals the whole process group. Keep native
            # encoding in this worker so its graceful-stop handler owns the save.
            dataset.save_episode(parallel_encoding=False)
            saved = dataset.meta.total_episodes
            print(f"Saved take {saved}/{total}", flush=True)
        if controls.stop_requested or saved >= total or reset_time_s == 0:
            continue
        print("Reset scene using the leader; N/right starts the next take", flush=True)
        with controls.phase("reset"):
            capture(dataset=None, control_time_s=reset_time_s)


def _source_time(robot):
    sampled_at = robot.last_observation_at
    if isinstance(sampled_at, bool) or not math.isfinite(sampled_at):
        raise ValueError("Observation has no valid source time")
    return sampled_at


def _wait_for_fresh_feedback(robot, controls, max_age, *, timed):
    started = time.monotonic()
    deadline = started + 5.0
    print("Waiting for fresh complete follower feedback", flush=True)
    while not controls.interrupted():
        try:
            observation, timing = _read_observation(robot, timed=timed)
        except DeviceNotConnectedError as error:
            if not str(error).startswith("LeKiwi observation timeout:"):
                raise
        else:
            sampled_at = _source_time(robot)
            now = time.monotonic()
            if sampled_at >= started and -SOURCE_EPSILON <= now - sampled_at <= max_age and now <= deadline:
                return observation, sampled_at, timing
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError("No fresh complete follower observation within 5 seconds")
        time.sleep(min(0.005, remaining))
    return None


def _read_observation(robot, *, timed):
    if timed:
        return robot.get_observation_with_timing()
    return robot.get_observation(), None


def record_loop(
    *, robot, leader, mapping, controls, fps, control_hz, single_task, control_time_s, dataset=None, alignment=None,
):
    """Dispatch arm commands at control_hz and record causal pairs at fps."""
    period = 1.0 / fps
    recording = dataset is not None
    if alignment is None:
        alignment = AlignmentLimits.from_config({
            "fps": fps, "control_hz": control_hz,
            "observation_timeout_s": robot.config.observation_timeout_s,
            "command_timeout_s": getattr(robot.config, "command_timeout_s", 0.3),
        })
    max_age = min(float(robot.config.observation_timeout_s), alignment.max_gap_ns / NS_PER_SECOND)
    first = _wait_for_fresh_feedback(robot, controls, max_age, timed=recording)
    if first is None:
        return
    observation, sampled_at, observation_timing = first
    timer = CycleTimer(control_hz, records_data=False, report=lambda line: print(line, flush=True))
    started = next_sample = time.monotonic()
    previous_pair = None
    frames = 0
    commands = 0
    last_rejection = None
    failure = None
    try:
        while not controls.interrupted():
            now = time.monotonic()
            elapsed = min(now - started, control_time_s)
            if recording and cadence_fell_short(elapsed, frames, fps):
                reason = f": {last_rejection}" if last_rejection is not None else ""
                raise RuntimeError(f"Recording sample cadence fell below {fps} FPS tolerance after {elapsed:.3f}s{reason}")
            if now - started + TIMER_EPSILON >= control_time_s:
                if recording and not frames and last_rejection is not None:
                    raise RuntimeError(f"No aligned recording samples: {last_rejection}")
                break
            timer.tick()
            sample_due = now + TIMER_EPSILON >= next_sample
            if sample_due and commands:
                with timer.section("observe"):
                    observation, observation_timing = _read_observation(robot, timed=recording)
                    sampled_at = _source_time(robot)
            age = time.monotonic() - sampled_at
            if age < -SOURCE_EPSILON or age > max_age:
                raise RuntimeError(f"Follower observation source is stale ({age:.3f}s old)")
            pair_due = recording and sample_due
            if pair_due:
                try:
                    candidate = observation_before_decision(observation_timing, time.monotonic(), alignment)
                    if previous_pair is not None and not sources_advance(previous_pair, candidate):
                        pair_due = False
                        last_rejection = "waiting for a new arm read and both camera frames"
                except PairOutsideTolerance as error:
                    pair_due = False
                    last_rejection = str(error)

            with timer.section("teleop"):
                # The decision time is the start of the leader read for this command.
                decision_at = time.monotonic()
                leader_action = leader.get_action()
                leader_end = time.monotonic()
                command = mapping.map_action(leader_action)
            if controls.interrupted():
                break
            with timer.section("send"):
                if pair_due:
                    sent, dispatch_timing = robot.send_action_with_timing(command, sampled_at=decision_at)
                else:
                    robot.send_action(command, sampled_at=decision_at)
            commands += 1
            if sample_due and not recording:
                next_sample = started + (math.floor((now - started + TIMER_EPSILON) / period) + 1) * period
            if pair_due:
                try:
                    pair = paired_timing(observation_timing, decision_at, leader_end, dispatch_timing, alignment)
                except PairOutsideTolerance as error:
                    last_rejection = str(error)
                else:
                    if previous_pair is not None:
                        validate_pair_progress(previous_pair, pair, alignment)
                    with timer.section("record"):
                        observation_frame = build_dataset_frame(dataset.features, observation, prefix=OBS_STR)
                        action_frame = build_dataset_frame(dataset.features, sent, prefix=ACTION)
                        dataset.add_frame(observation_frame | action_frame | timing_frame(pair) | {"task": single_task})
                    previous_pair = pair
                    frames += 1
                    last_rejection = None
                    # Resume on the fixed grid. A missed slot must not make the next
                    # control tick eligible for a catch-up frame in the same slot.
                    slot = math.floor((decision_at - started + TIMER_EPSILON) / period)
                    next_sample = started + (slot + 1) * period
            timer.wait()
    except ActionDispatchCancelled:
        if not controls.interrupted():
            raise
    except BaseException as error:
        failure = error
        raise
    finally:
        # Retire the last arm target and stop the base before saving or resetting.
        try:
            robot.stop_base()
        except Exception as stop_error:
            if failure is None:
                raise
            failure.add_note(f"Motion stop also failed: {stop_error}")
        finally:
            timer.log_run_summary()
            elapsed = max(time.monotonic() - started, SOURCE_EPSILON)
            print(f"Recording cadence: {commands} commands ({commands / elapsed:.1f} Hz), "
                  f"{frames} frames ({frames / elapsed:.1f} FPS)", flush=True)
