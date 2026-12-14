"""Monotonic software intervals carried alongside LeKiwi observations and actions."""

import math
from pathlib import Path
from uuid import UUID

from . import freshness


TIMING_VERSION = 1
VERIFIED_CLOCK_KIND = "linux_boot_id"


def _clock_kind() -> str:
    try:
        boot_id = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        if str(UUID(boot_id)) == boot_id == freshness.CLOCK_ID:
            return VERIFIED_CLOCK_KIND
    except (OSError, ValueError):
        pass
    return "unverified"


CLOCK_KIND = _clock_kind()


def _identity() -> dict:
    return {"version": TIMING_VERSION, "clock_domain": freshness.CLOCK_ID, "clock_kind": CLOCK_KIND}


def require_verified_clock() -> None:
    if CLOCK_KIND != VERIFIED_CLOCK_KIND:
        raise ValueError("LeKiwi source timing requires a verified Linux boot clock domain")


def observation_timing(arm: dict, cameras: dict) -> dict:
    return _identity() | {"arm": arm, "cameras": cameras}


def action_timing(sampled_at: float, submit_start: float, submit_end: float) -> dict:
    return _identity() | {
        "command_sampled_at_s": sampled_at,
        "submit_start_s": submit_start,
        "submit_end_s": submit_end,
    }


def oldest_source_start(timing: dict) -> float:
    return min([
        timing["arm"]["read_start_s"],
        *(camera["retrieve_start_s"] for camera in timing["cameras"].values()),
    ])


def _validate_interval(interval: dict, start_key: str, end_key: str, now: float) -> None:
    if not isinstance(interval, dict) or set(interval) != {start_key, end_key}:
        raise ValueError("Incomplete LeKiwi source interval")
    start, end = interval[start_key], interval[end_key]
    if any(type(value) not in (int, float) or not math.isfinite(value) for value in (start, end)):
        raise ValueError("Invalid LeKiwi source interval")
    if not start <= end <= now + 1e-6:
        raise ValueError("Unordered or future LeKiwi source interval")


def validate_observation_timing(timing: dict, camera_names, sampled_at: float, now: float) -> None:
    identity = _identity()
    if not isinstance(timing, dict) or set(timing) != {*identity, "arm", "cameras"}:
        raise ValueError("Incomplete LeKiwi observation timing")
    if type(timing["version"]) is not int or any(timing[key] != value for key, value in identity.items()):
        raise ValueError("Incompatible LeKiwi source timing clock domain or version")
    _validate_interval(timing["arm"], "read_start_s", "read_end_s", now)
    cameras = timing["cameras"]
    if not isinstance(cameras, dict) or set(cameras) != set(camera_names):
        raise ValueError("LeKiwi camera timing does not match the observation frames")
    for interval in cameras.values():
        _validate_interval(interval, "retrieve_start_s", "retrieve_end_s", now)
    if sampled_at != oldest_source_start(timing):
        raise ValueError("LeKiwi observation freshness does not match its source intervals")


def validate_source_progress(timing: dict, previous: dict) -> None:
    """Check both interval endpoints for each source shared by validated observations."""
    if any(timing["arm"][key] < value for key, value in previous["arm"].items()):
        raise ValueError("LeKiwi arm source interval moved backwards")
    for name, current in timing["cameras"].items():
        prior = previous["cameras"].get(name)
        if prior is not None and any(current[key] < value for key, value in prior.items()):
            raise ValueError(f"LeKiwi camera source interval moved backwards: {name}")
