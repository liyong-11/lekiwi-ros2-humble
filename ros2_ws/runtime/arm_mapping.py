"""Map calibrated SO-101 samples to the six LeKiwi arm targets."""

import json
import math
from bisect import bisect_left
from dataclasses import dataclass
from pathlib import Path

LEADER_JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
ARM_POSITION_KEYS = tuple(f"arm_{name}.pos" for name in LEADER_JOINTS)


def wrap180(angle):
    return (angle + 180.0) % 360.0 - 180.0


def finite_float(value):
    if isinstance(value, bool):
        raise ValueError(f"Expected a numeric value, got {value!r}")
    result = float(value)
    if not math.isfinite(result):
        raise ValueError(f"Expected a finite value, got {value!r}")
    return result


def read_mapping_file(cfg, key):
    filename = cfg.get(key)
    if filename is None:
        return {}
    path = Path(filename).expanduser()
    if not path.is_absolute():
        path = Path(cfg["_config_path"]).resolve().parent / path
    with path.open(encoding="utf-8") as source:
        result = json.load(source)
    if not isinstance(result, dict):
        raise ValueError(f"Expected a JSON object in {path}")
    return result


@dataclass(frozen=True)
class ArmMapping:
    offsets: dict
    scales: dict
    gripper_points: tuple

    @classmethod
    def from_config(cls, cfg):
        offsets = read_mapping_file(cfg, "teleop_offset_path") | cfg.get("_offset_overrides", {})
        scales = read_mapping_file(cfg, "teleop_scale_path") | cfg.get("_scale_overrides", {})
        invalid = (offsets.keys() | scales.keys()) - set(LEADER_JOINTS)
        if invalid:
            raise ValueError(f"Unknown calibration joints: {sorted(invalid)}")
        gripper = read_mapping_file(cfg, "teleop_gripper_map_path")
        points = ()
        if cfg.get("teleop_gripper_map_path") is not None:
            points = tuple(sorted((finite_float(x), finite_float(y)) for x, y in gripper["points"]))
            if len(points) < 2 or any(
                not 0 <= y <= 100 or (index and points[index - 1][0] == x)
                for index, (x, y) in enumerate(points)
            ):
                raise ValueError("Gripper mapping needs distinct inputs and at least two targets in 0–100")
        return cls(
            {name: finite_float(value) for name, value in offsets.items()},
            {name: finite_float(value) for name, value in scales.items()},
            points,
        )

    def _gripper_target(self, value):
        points = self.gripper_points
        index = bisect_left(points, (value, -math.inf))
        if index == 0:
            return points[0][1]
        if index == len(points):
            return points[-1][1]
        left_x, left_y = points[index - 1]
        right_x, right_y = points[index]
        return left_y + (right_y - left_y) * (value - left_x) / (right_x - left_x)

    def map_action(self, action):
        result = {}
        for joint, key in zip(LEADER_JOINTS, ARM_POSITION_KEYS):
            value = finite_float(action[f"{joint}.pos"])
            target = value * self.scales.get(joint, 1.0) + self.offsets.get(joint, 0.0)
            if joint == "gripper":
                if self.gripper_points:
                    target = self._gripper_target(value)
                target = max(0.0, min(100.0, target))
            elif joint == "wrist_roll":
                target = wrap180(target)
            result[key] = finite_float(target)
        return result
