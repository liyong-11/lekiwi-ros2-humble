#!/usr/bin/env python

# Copyright 2024 The HuggingFace Inc. team. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import json
import logging
import math
import time
from dataclasses import dataclass, field
from threading import Event, Lock, Thread

import cv2
import draccus
import zmq

from .config_lekiwi import LeKiwiConfig, LeKiwiHostConfig
from .freshness import source_time, stamp, unpack_command
from .lekiwi import BASE_KEYS, LeKiwi
from .timing import observation_timing, oldest_source_start, validate_observation_timing


logger = logging.getLogger(__name__)
ZERO_BASE = dict.fromkeys(BASE_KEYS, 0.0)


@dataclass
class LeKiwiServerConfig:
    """Configuration for the LeKiwi host script."""

    robot: LeKiwiConfig = field(default_factory=LeKiwiConfig)
    host: LeKiwiHostConfig = field(default_factory=LeKiwiHostConfig)
    allow_calibration_prompt: bool = True


class LeKiwiHost:
    def __init__(self, config: LeKiwiHostConfig):
        self.zmq_context = zmq.Context()
        try:
            self.zmq_cmd_socket = self.zmq_context.socket(zmq.PULL)
            self.zmq_cmd_socket.setsockopt(zmq.CONFLATE, 1)
            self.zmq_cmd_socket.bind(f"tcp://*:{config.port_zmq_cmd}")
            self.zmq_observation_socket = self.zmq_context.socket(zmq.PUSH)
            # Conflation cannot carry multipart JPEG messages.
            self.zmq_observation_socket.setsockopt(zmq.SNDHWM, 2)
            self.zmq_observation_socket.bind(f"tcp://*:{config.port_zmq_observations}")
        except BaseException:
            self.disconnect()
            raise
        self.connection_time_s = config.connection_time_s
        self.watchdog_timeout_ms = config.watchdog_timeout_ms
        self.max_loop_freq_hz = config.max_loop_freq_hz
        self.observation_hz = config.observation_hz
        self.observation_timeout_s = config.observation_timeout_s

    def disconnect(self):
        self.zmq_context.destroy(linger=0)


class ObservationEncoder:
    """Encode the latest pending snapshot away from the motor control loop."""

    def __init__(self, cameras, frequency, timeout):
        if not math.isfinite(frequency) or frequency <= 0:
            raise ValueError("observation_hz must be finite and positive")
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("observation timeout must be finite and positive")
        self.cameras, self.interval, self.timeout = cameras, 1.0 / frequency, timeout
        self.lock, self.pending_event, self.stopped = Lock(), Event(), Event()
        self.pending = self.result = None
        self.thread = Thread(target=self._run, name="lekiwi-jpeg", daemon=True)
        self.thread.start()

    def submit(self, state):
        with self.lock:
            self.pending = state
            self.pending_event.set()

    def take(self):
        with self.lock:
            result, self.result = self.result, None
        if result is None or time.monotonic() - result[0] >= self.timeout:
            return None
        return result

    def _run(self):
        next_frame = None
        last_error = float("-inf")
        while not self.stopped.wait(0.0 if next_frame is None else max(0.0, next_frame - time.monotonic())):
            if not self.pending_event.wait(0.1):
                continue
            if self.stopped.is_set():
                break
            with self.lock:
                state, self.pending = self.pending, None
                self.pending_event.clear()
            if state is None:
                continue
            now = time.monotonic()
            if next_frame is None:
                next_frame = now + self.interval
            else:
                # Preserve the cadence grid; skip slots missed during a stall.
                slots = max(1, math.floor((now - next_frame) / self.interval) + 1)
                next_frame += slots * self.interval
            try:
                now = time.monotonic()
                captured_at = source_time(state, self.timeout, now)
                state_meta = state["_lekiwi"]
                timed = "timing" in state_meta
                if timed:
                    validate_observation_timing(state_meta["timing"], (), captured_at, now)
                camera_timing = {}
                frames = []
                for name, camera in self.cameras.items():
                    if timed:
                        image, camera_timing[name] = camera.read_latest_with_timing(self.timeout * 1000)
                    else:
                        image, image_at = camera.read_latest_with_timestamp(self.timeout * 1000)
                        captured_at = min(captured_at, image_at)
                    if image.shape != (camera.height, camera.width, 3):
                        raise ValueError(f"Incomplete LeKiwi camera frame: {name}")
                    ok, jpeg = cv2.imencode(".jpg", image, [int(cv2.IMWRITE_JPEG_QUALITY), 90])
                    if not ok:
                        raise ValueError(f"LeKiwi camera JPEG failed: {name}")
                    frames.append(jpeg.tobytes())
                now = time.monotonic()
                meta = stamp(captured_at)
                if timed:
                    timing = observation_timing(state_meta["timing"]["arm"], camera_timing)
                    captured_at = oldest_source_start(timing)
                    validate_observation_timing(timing, self.cameras, captured_at, now)
                    meta = stamp(captured_at) | {"timing": timing}
                header = state | {"_cams": list(self.cameras), "_lekiwi": meta}
                source_time(header, self.timeout, now)
                packet = [json.dumps(header, allow_nan=False).encode(), *frames]
                with self.lock:
                    self.result = captured_at, packet
            except Exception:
                if time.monotonic() - last_error >= 1.0:
                    logger.exception("Skipping incomplete LeKiwi observation")
                    last_error = time.monotonic()

    def close(self):
        self.stopped.set()
        self.pending_event.set()
        self.thread.join(timeout=2.0)


def _receive_command(host, timeout):
    try:
        message = host.zmq_cmd_socket.recv_string(zmq.NOBLOCK)
    except zmq.Again:
        return None
    packet = json.loads(message)
    action, sampled_at = unpack_command(packet, timeout)
    if any(type(value) not in (int, float) or not math.isfinite(value) for value in action.values()):
        raise ValueError("LeKiwi command values must be finite numbers")
    meta = packet["_lekiwi"]
    deadline = min(sampled_at + timeout, meta["expires_at"])
    return action, sampled_at, deadline, meta.get("retire_before")


def _send_observation(host, frames):
    try:
        host.zmq_observation_socket.send_multipart(frames, flags=zmq.NOBLOCK)
    except zmq.Again:
        pass


def run_host_loop(robot, host, encoder):
    """Own motor and ZeroMQ operations in one thread and retain per-joint leases."""
    timeout = min(host.watchdog_timeout_ms / 1000, 0.3)
    observation_timeout = host.observation_timeout_s
    if not all(math.isfinite(value) and value > 0 for value in (timeout, host.max_loop_freq_hz)):
        raise ValueError("Host control rate and command timeout must be finite and positive")
    interval = 1.0 / host.max_loop_freq_hz
    start = time.monotonic()
    base_deadline = float("inf")
    latest_observation = stop_at = float("-inf")
    arm_targets = {}
    velocity_keys = {f"{name}.pos" for name in robot.arm_velocity_motors}
    stop_pending = False

    while time.monotonic() - start < host.connection_time_s:
        cycle = time.monotonic()
        try:
            observation = encoder.take()
            if observation is not None:
                captured_at, frames = observation
                latest_observation = max(latest_observation, captured_at)
                _send_observation(host, frames)

            # Source timing is checked before any target is applied. Exact
            # zero-base packets retire arm targets without needing feedback.
            try:
                command = _receive_command(host, timeout)
            except (ValueError, UnicodeError) as exc:
                logger.debug("Rejected LeKiwi command: %s", exc)
                command = None
            if command is not None:
                action, sampled_at, _, retire_before = command
                if action == ZERO_BASE:
                    stop_at = max(stop_at, sampled_at if retire_before is None else retire_before)
                    stop_pending, command = True, None
                elif retire_before is not None and retire_before > stop_at:
                    # A newer motion packet may replace the stop in either
                    # queue. Complete that stop before applying the packet.
                    stop_at, stop_pending = retire_before, True

            expired_arm = any(cycle >= deadline for _, deadline in arm_targets.values())
            stale_feedback = cycle >= latest_observation + observation_timeout
            if expired_arm or (stale_feedback and (arm_targets or math.isfinite(base_deadline))):
                stop_pending = True

            if stop_pending:
                arm_targets.clear()
                base_deadline = float("inf")
                robot.stop_motion()
                stop_pending = False
            elif cycle >= base_deadline:
                robot.stop_base()
                base_deadline = float("inf")

            # Serial telemetry loss must retire the last action. Sampling time
            # is captured before the bus read so a slow read cannot refresh it.
            state, timing = robot.get_observation_with_timing(include_cameras=False)
            encoder.submit(state | {"_lekiwi": stamp(oldest_source_start(timing)) | {"timing": timing}})

            now = time.monotonic()
            feedback_deadline = latest_observation + observation_timeout
            if now >= feedback_deadline:
                continue
            commanded_keys = set()
            if command is not None:
                action, sampled_at, deadline, _ = command
                if stop_at < sampled_at and now < deadline:
                    applied = robot.send_action(action, expires_at=min(deadline, feedback_deadline))
                    commanded_keys = set(applied)
                    for key in commanded_keys:
                        if key.endswith(".pos"):
                            arm_targets[key] = (action[key], deadline)
                    if set(BASE_KEYS) <= commanded_keys:
                        base_deadline = deadline if any(action[key] for key in BASE_KEYS) else float("inf")

            # The original position target is needed to close the wrist loop
            # across packet gaps, bounded by its original lease.
            refresh = (velocity_keys & arm_targets.keys()) - commanded_keys
            if refresh:
                deadline = min(feedback_deadline, *(arm_targets[key][1] for key in refresh))
                robot.send_action({key: arm_targets[key][0] for key in refresh}, expires_at=deadline)
        except Exception:
            if not stop_pending:
                logger.exception("LeKiwi host cycle failed; retiring motion")
            arm_targets.clear()
            base_deadline = float("inf")
            latest_observation = float("-inf")
            stop_at = time.monotonic()
            stop_pending = True
            try:
                robot.stop_motion()
            except Exception:
                logger.debug("LeKiwi motion stop will be retried", exc_info=True)
            else:
                stop_pending = False
        finally:
            time.sleep(max(0.0, interval - (time.monotonic() - cycle)))


@draccus.wrap()
def main(cfg: LeKiwiServerConfig) -> None:
    robot = LeKiwi(cfg.robot)
    host = encoder = None
    try:
        robot.connect(allow_calibration_prompt=cfg.allow_calibration_prompt)
        host = LeKiwiHost(cfg.host)
        encoder = ObservationEncoder(robot.cameras, host.observation_hz, host.observation_timeout_s)
        logger.info("LeKiwi ready at %.1f Hz control and %.1f Hz observations", host.max_loop_freq_hz,
                    host.observation_hz)
        run_host_loop(robot, host, encoder)
    except KeyboardInterrupt:
        logger.info("LeKiwi host interrupted")
    finally:
        # Stop and release motor resources before waiting for a camera encode.
        try:
            robot.disconnect()
        finally:
            try:
                if encoder is not None:
                    encoder.close()
            finally:
                if host is not None:
                    host.disconnect()


if __name__ == "__main__":
    main()
