"""Hardware-independent conversion, validation and exclusive command ownership."""

import json
import math

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
POSITION_KEYS = tuple("arm_" + name + ".pos" for name in (*JOINTS, "gripper"))
VELOCITY_KEYS = ("x.vel", "y.vel", "theta.vel")
KEYS = POSITION_KEYS + VELOCITY_KEYS
ZERO_BASE = dict.fromkeys(VELOCITY_KEYS, 0.0)


def finite(value):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError("Values must be finite numbers")
    return float(value)


def parse_header(frames):
    try:
        if not frames:
            raise ValueError("Empty observation")
        header = json.loads(frames[0])
        names = header["_cams"]
        if (
            not isinstance(names, list)
            or len(names) != len(set(names))
            or any(name not in ("front", "wrist") for name in names)
            or len(frames) != len(names) + 1
        ):
            raise ValueError("Invalid camera list/frame count")
        state = {key: finite(header[key]) for key in KEYS}
        if not 0 <= state["arm_gripper.pos"] <= 100:
            raise ValueError("Gripper state must be in [0,100]")
        return state, names
    except (KeyError, TypeError, json.JSONDecodeError, UnicodeError) as exc:
        raise ValueError("Malformed host observation") from exc


class Controller:
    def __init__(self, command_timeout=0.3, observation_timeout=0.5, max_linear=0.3, max_angular_deg=90.0):
        for value in (command_timeout, observation_timeout, max_linear, max_angular_deg):
            if finite(value) <= 0:
                raise ValueError("Timeouts and speed limits must be positive")
        self.command_timeout = min(command_timeout, 0.3)
        self.observation_timeout = observation_timeout
        self.max_linear, self.max_angular_deg = max_linear, max_angular_deg
        self.mode, self.stopped = "ros", False
        self.state, self.observed_at = None, float("-inf")
        self._source_since = float("-inf")
        self._last_external_sample = float("-inf")
        self._targets = {}
        self._stop_pending = False
        self._retire_before = float("-inf")

    def observe(self, state, now):
        checked = {k: finite(state[k]) for k in KEYS}
        if not 0 <= checked["arm_gripper.pos"] <= 100:
            raise ValueError("Invalid gripper state")
        if now <= self.observed_at:
            return
        if now - self.observed_at > self.observation_timeout and self._targets:
            self._retire(now)
            self._source_since = now
        self.state, self.observed_at = checked, now

    def _fresh(self, now):
        return self.state is not None and 0 <= now - self.observed_at < self.observation_timeout

    def _lease(self, sampled_at, now, expires_at=None):
        sampled_at = finite(sampled_at)
        deadline = sampled_at + self.command_timeout
        if expires_at is not None:
            deadline = min(deadline, finite(expires_at))
        if not max(self._source_since, self._retire_before) <= sampled_at <= now < deadline:
            raise ValueError("Stale or invalid control sample")
        return sampled_at, deadline

    def _ros_command(self, now, sampled_at=None):
        if self.mode != "ros" or self.stopped:
            raise ValueError("ROS control is inactive or emergency stop is latched")
        if not self._fresh(now):
            raise ValueError("No fresh host observation")
        return self._lease(now if sampled_at is None else sampled_at, now)

    def _accept(self, values, lease):
        sampled_at, deadline = lease
        for key, value in values.items():
            previous = self._targets.get(key)
            if previous is None or sampled_at >= previous[1]:
                self._targets[key] = (value, sampled_at, deadline)
        self._stop_pending = True

    def _limited(self, x, y, theta):
        x, y, theta = finite(x), finite(y), finite(theta)
        norm = math.hypot(x, y)
        if norm > self.max_linear:
            x, y = x * self.max_linear / norm, y * self.max_linear / norm
        return x, y, max(-self.max_angular_deg, min(theta, self.max_angular_deg))

    def twist(self, x, y, angular_radians, now, *, sampled_at=None):
        lease = self._ros_command(now, sampled_at)
        velocity = self._limited(x, y, math.degrees(finite(angular_radians)))
        self._accept(dict(zip(VELOCITY_KEYS, velocity)), lease)

    def arm(self, names, positions, now, *, sampled_at=None):
        lease = self._ros_command(now, sampled_at)
        if (
            not names
            or len(names) != len(positions)
            or len(set(names)) != len(names)
            or any(name not in (*JOINTS, "gripper") for name in names)
        ):
            raise ValueError("Expected unique joint names and matching positions")
        goals = {}
        for name, position in zip(names, positions):
            value = finite(position)
            if name == "gripper":
                if not 0 <= value <= 100:
                    raise ValueError("Gripper target must be in [0,100]")
            else:
                value = finite(math.degrees(value))
            goals[f"arm_{name}.pos"] = value
        self._accept(goals, lease)

    def gripper(self, value, now, *, sampled_at=None):
        self.arm(["gripper"], [value], now, sampled_at=sampled_at)

    def _retire(self, sampled_at):
        self._retire_before = max(self._retire_before, sampled_at)
        self._targets.clear()
        self._stop_pending = True

    def select(self, mode, now):
        if mode not in ("ros", "record", "policy") or self.stopped:
            raise ValueError("Invalid mode or emergency stop is latched")
        self._retire(now)
        self.mode, self._source_since = mode, now
        self._last_external_sample = float("-inf")

    def external(self, source, data, now, *, sampled_at=None, expires_at=None, retire_before=None):
        if self.mode != source or self.stopped:
            return False
        try:
            lease = self._lease(now if sampled_at is None else sampled_at, now, expires_at)
            if lease[0] <= self._last_external_sample:
                return False
            if not isinstance(data, dict):
                return False
            clean = {key: finite(value) for key, value in data.items()}
            if retire_before is not None and finite(retire_before) > lease[0]:
                return False
            if clean == ZERO_BASE:
                self._retire(lease[0] if retire_before is None else retire_before)
            elif set(clean) in (set(POSITION_KEYS), set(KEYS)) and self._fresh(now):
                if not 0 <= clean["arm_gripper.pos"] <= 100:
                    return False
                velocity = self._limited(*(clean.get(key, 0.0) for key in VELOCITY_KEYS))
                if retire_before is not None and retire_before > self._retire_before:
                    self._retire(retire_before)
                self._accept(clean | dict(zip(VELOCITY_KEYS, velocity)), lease)
            else:
                return False
        except (ValueError, TypeError, KeyError):
            return False
        self._last_external_sample = lease[0]
        return True

    def estop(self, enabled, now):
        self._retire(now)
        self.mode, self.stopped, self._source_since = "ros", enabled, now
        self._stop_pending = enabled

    def stop_sent(self):
        """Finish the stop handoff once ZeroMQ accepts it."""
        self._targets.clear()
        self._stop_pending = False

    def action(self, now):
        if self.stopped or not self._fresh(now):
            if self._targets:
                self._retire(now)
                self._source_since = now
        elif self._targets:
            last_deadline = max(target[2] for target in self._targets.values())
            self._targets = {
                key: target for key, target in self._targets.items()
                if now < target[2]
            }
            if not self._targets:
                self._retire(last_deadline)
        if self._targets:
            action = ZERO_BASE | {key: value for key, (value, _, _) in self._targets.items()}
            if action == ZERO_BASE:
                self._retire(max(target[1] for target in self._targets.values()))
            return action
        return ZERO_BASE.copy() if self._stop_pending else None

    def packet_timing(self):
        timing = {"retire_before": self._retire_before} if math.isfinite(self._retire_before) else {}
        if not self._targets:
            return timing
        # One packet carries several joints. The oldest source and earliest
        # deadline bound the packet as a whole, including the feedback age.
        return dict(
            **timing,
            sampled_at=min(target[1] for target in self._targets.values()),
            expires_at=min(
                self.observed_at + self.observation_timeout,
                *(target[2] for target in self._targets.values()),
            ),
        )
