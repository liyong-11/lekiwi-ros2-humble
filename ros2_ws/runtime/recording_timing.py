"""Pair arm-only recording rows on the verified same-host monotonic clock."""

from dataclasses import asdict, dataclass
import math
from uuid import UUID

import numpy as np


TIMING_VERSION = 1
CLOCK_KIND = "linux_boot_id"
CLOCK_FIELD = "timing.clock_domain"
DECISION_FIELD = "timing.decision_ns"
CAMERAS = ("front", "wrist")
SOURCE_NAMES = ("arm", *CAMERAS)
MIN_RECORDING_RATE_RATIO = 0.98
RECORDING_JITTER_FRAMES = 2
NS_PER_SECOND = 1_000_000_000
TIMING_FIELDS = (
    *(f"timing.{name}_{boundary}_ns" for name in SOURCE_NAMES for boundary in ("start", "end")),
    "timing.client_ready_ns",
    DECISION_FIELD,
    "timing.leader_end_ns",
    "timing.submit_start_ns",
    "timing.submit_end_ns",
)


class PairOutsideTolerance(ValueError):
    """A valid observation or submission missed the recording alignment window."""


def _seconds(value, name):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{name} must be a finite positive number")
    return value


def _ns(value, name):
    _seconds(value, name)
    if value >= 2**63 / NS_PER_SECOND:
        raise ValueError(f"{name} exceeds the int64 nanosecond range")
    result = round(value * NS_PER_SECOND)
    if not 0 < result < 2**63:
        raise ValueError(f"{name} is outside the int64 nanosecond range")
    return result


@dataclass(frozen=True)
class AlignmentLimits:
    fps: int
    control_hz: float
    max_skew_ns: int
    max_age_ns: int
    max_dispatch_ns: int

    def __post_init__(self):
        if type(self.fps) is not int or self.fps <= 0:
            raise ValueError("fps must be a positive integer")
        if _seconds(self.control_hz, "control_hz") < self.fps:
            raise ValueError("control_hz must be at least the dataset fps")
        for name in ("max_skew_ns", "max_age_ns", "max_dispatch_ns"):
            value = getattr(self, name)
            if type(value) is not int or not 0 < value < 2**63:
                raise ValueError(f"Timing {name} must be a positive int64")
        if self.max_skew_ns > self.max_age_ns:
            raise ValueError("Recording alignment skew limit must be at most the age limit")
        if self.max_dispatch_ns > 300_000_000:
            raise ValueError("Recording alignment dispatch limit cannot exceed the transport limit of 0.3 s")

    @classmethod
    def from_config(cls, cfg):
        fps = cfg["fps"]
        control_hz = _seconds(cfg.get("control_hz", 60), "control_hz")
        if type(fps) is not int or fps <= 0:
            raise ValueError("fps must be a positive integer")
        observation_timeout = _seconds(cfg.get("observation_timeout_s", 0.5), "observation_timeout_s")
        command_timeout = min(_seconds(cfg.get("command_timeout_s", 0.3), "command_timeout_s"), 0.3)
        standard_window = 1 / fps + 1 / control_hz
        age_key = "recording_alignment_max_age_s"
        skew_key = "recording_alignment_max_skew_s"
        dispatch_key = "recording_alignment_max_dispatch_s"
        age = _seconds(cfg.get(age_key, min(observation_timeout, 1 / fps + standard_window)), age_key)
        skew = _seconds(cfg.get(skew_key, min(age, standard_window)), skew_key)
        dispatch = _seconds(cfg.get(dispatch_key, min(command_timeout, standard_window)), dispatch_key)
        if age > observation_timeout:
            raise ValueError(f"{age_key} cannot exceed observation_timeout_s")
        if dispatch > command_timeout:
            raise ValueError(f"{dispatch_key} cannot exceed the effective command timeout")
        return cls(fps, control_hz, _ns(skew, skew_key), _ns(age, age_key), _ns(dispatch, dispatch_key))

    @property
    def max_gap_ns(self):
        return round((2 / self.fps + 1 / self.control_hz) * NS_PER_SECOND)


def timing_features(limits):
    fields = {name: {"dtype": "int64", "shape": (1,), "names": None} for name in TIMING_FIELDS}
    fields[CLOCK_FIELD] = {"dtype": "string", "shape": (1,), "names": None}
    fields[DECISION_FIELD]["info"] = {
        "schema_version": TIMING_VERSION,
        "clock_kind": CLOCK_KIND,
        **asdict(limits),
    }
    return fields


def timing_schema(features, fps):
    """Return the stored limits or None for a schema with no timing features at all."""
    actual = {name for name in features if name.startswith("timing.")}
    if not actual:
        return None
    if actual != {*TIMING_FIELDS, CLOCK_FIELD}:
        raise ValueError("Dataset timing schema is incomplete or unsupported")
    info = features[DECISION_FIELD].get("info")
    if (
        not isinstance(info, dict)
        or type(info.get("schema_version")) is not int
        or info["schema_version"] != TIMING_VERSION
        or info.get("clock_kind") != CLOCK_KIND
    ):
        raise ValueError("Dataset timing schema version or clock kind is unsupported")
    try:
        limits = AlignmentLimits(**{key: value for key, value in info.items() if key not in ("schema_version", "clock_kind")})
    except TypeError as error:
        raise ValueError("Dataset timing schema contains invalid recording limits") from error
    if limits.fps != fps:
        raise ValueError("Dataset timing FPS disagrees with the native dataset FPS")
    for name, expected in timing_features(limits).items():
        feature = features[name]
        if feature.get("dtype") != expected["dtype"] or tuple(feature.get("shape", ())) != (1,):
            raise ValueError(f"Dataset timing column {name} has an invalid dtype or shape")
    return limits


def _clock_id(value):
    if isinstance(value, str):
        try:
            parsed = UUID(value)
        except ValueError:
            pass
        else:
            if parsed.int and str(parsed) == value:
                return value
    raise ValueError("Timing requires the canonical Linux boot UUID")


def _timing_domain(timing):
    if (
        type(timing.get("version")) is not int
        or timing["version"] != TIMING_VERSION
        or timing.get("clock_kind") != CLOCK_KIND
    ):
        raise ValueError("Recording requires supported native Linux boot clock timing")
    return _clock_id(timing.get("clock_domain"))


def _observation_times(observation):
    domain = _timing_domain(observation)
    cameras = observation.get("cameras")
    if not isinstance(cameras, dict) or set(cameras) != set(CAMERAS):
        raise ValueError("Recording timing requires both front and wrist camera source times")
    arm = observation["arm"]
    sources = {"arm": (arm["read_start_s"], arm["read_end_s"])}
    for name, camera in cameras.items():
        sources[name] = (camera["retrieve_start_s"], camera["retrieve_end_s"])
    row = {CLOCK_FIELD: domain}
    for name, (start, end) in sources.items():
        row[f"timing.{name}_start_ns"] = _ns(start, f"{name} source start")
        row[f"timing.{name}_end_ns"] = _ns(end, f"{name} source end")
    row["timing.client_ready_ns"] = _ns(observation["client_ready_at_s"], "client ready time")
    return row


def _validate_observation(row, limits):
    starts = [row[f"timing.{name}_start_ns"] for name in SOURCE_NAMES]
    ends = [row[f"timing.{name}_end_ns"] for name in SOURCE_NAMES]
    ready = row["timing.client_ready_ns"]
    decision = row[DECISION_FIELD]
    if any(start > end for start, end in zip(starts, ends, strict=True)):
        raise ValueError("A recording source interval ends before it starts")
    if not max(ends) <= ready <= decision:
        raise ValueError("Observation contains a future source completion or client ready time")
    skew = max(ends) - min(ends)
    age = decision - min(starts)
    if skew > limits.max_skew_ns:
        raise PairOutsideTolerance(f"Observation source skew {skew / 1e6:.3f} ms exceeds recording tolerance")
    if age > limits.max_age_ns:
        raise PairOutsideTolerance(f"Observation sample age {age / 1e6:.3f} ms exceeds recording tolerance")
    return skew, age


def observation_before_decision(observation, decision_s, limits):
    row = _observation_times(observation)
    row[DECISION_FIELD] = _ns(decision_s, "decision time")
    _validate_observation(row, limits)
    return row


def paired_timing(observation, decision_s, leader_end_s, dispatch, limits):
    """Build one row before writing. The decision is the start of the leader read."""
    row = _observation_times(observation)
    if _timing_domain(dispatch) != row[CLOCK_FIELD]:
        raise ValueError("Observation and dispatch use different clock domains")
    if dispatch["command_sampled_at_s"] != decision_s:
        raise ValueError("Dispatch does not correspond to the paired leader read")
    row |= {
        DECISION_FIELD: _ns(decision_s, "decision time"),
        "timing.leader_end_ns": _ns(leader_end_s, "leader read end"),
        "timing.submit_start_ns": _ns(dispatch["submit_start_s"], "submit start"),
        "timing.submit_end_ns": _ns(dispatch["submit_end_s"], "submit end"),
    }
    validate_pair(row, limits)
    return row


def timing_frame(row):
    return {name: np.array([row[name]], dtype=np.int64) for name in TIMING_FIELDS} | {CLOCK_FIELD: row[CLOCK_FIELD]}


def validate_pair(row, limits):
    """Apply the same causal and quality checks to live and on-disk pairs."""
    _clock_id(row.get(CLOCK_FIELD))
    for name in TIMING_FIELDS:
        value = row.get(name)
        if type(value) is not int or not 0 < value < 2**63:
            raise ValueError(f"Missing or invalid time in {name}")
    skew, age = _validate_observation(row, limits)
    decision = row[DECISION_FIELD]
    submitted = row["timing.submit_end_ns"]
    if not decision <= row["timing.leader_end_ns"] <= row["timing.submit_start_ns"] <= submitted:
        raise ValueError("Leader and command submission times are out of causal order")
    dispatch = submitted - decision
    submit_age = age + dispatch
    if dispatch > limits.max_dispatch_ns:
        raise PairOutsideTolerance(f"Command dispatch latency {dispatch / 1e6:.3f} ms exceeds recording tolerance")
    if submit_age > limits.max_age_ns:
        raise PairOutsideTolerance(f"Observation sample expired before dispatch completed ({submit_age / 1e6:.3f} ms)")
    return skew, age, dispatch


def sources_advance(previous, row):
    if row[CLOCK_FIELD] != previous[CLOCK_FIELD]:
        raise ValueError("Recording changed clock domains within an episode")
    fields = [f"timing.{name}_{bound}_ns" for name in SOURCE_NAMES for bound in ("start", "end")]
    if any(row[key] < previous[key] for key in fields):
        raise ValueError("Recording source time moved backwards")
    return all(row[key] > previous[key] for key in fields)


def validate_pair_progress(previous, row, limits):
    if not sources_advance(previous, row):
        raise ValueError("Recording contains a duplicate observation source")
    if not previous[DECISION_FIELD] < row[DECISION_FIELD] or previous["timing.submit_end_ns"] > row[DECISION_FIELD]:
        raise ValueError("Recording decisions or submissions are out of causal order")
    if row[DECISION_FIELD] - previous[DECISION_FIELD] > limits.max_gap_ns:
        raise ValueError("Recording has a gap between paired samples")


def cadence_fell_short(elapsed_s, frames, fps):
    return elapsed_s * fps * MIN_RECORDING_RATE_RATIO > frames + RECORDING_JITTER_FRAMES
