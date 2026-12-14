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

# TODO(aliberts, Steven, Pepijn): use gRPC calls instead of zmq?

import json
import logging
import math
import time
from collections.abc import Callable
from copy import deepcopy
from dataclasses import dataclass
from functools import cached_property
from threading import Lock
from typing import TYPE_CHECKING

import cv2
import numpy as np

from lerobot.lerobot_types import RobotAction, RobotObservation
from lerobot.utils.constants import ACTION, OBS_STATE
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected
from lerobot.utils.errors import ActionDispatchCancelled, DeviceNotConnectedError
from lerobot.utils.import_utils import _zmq_available, require_package

if TYPE_CHECKING or _zmq_available:
    import zmq
else:
    zmq = None

from ..robot import Robot
from .config_lekiwi import LeKiwiClientConfig
from .freshness import command_packet, source_time, unpack_command
from .timing import action_timing, require_verified_clock, validate_observation_timing, validate_source_progress


ARM_KEYS = ("arm_shoulder_pan.pos", "arm_shoulder_lift.pos", "arm_elbow_flex.pos",
            "arm_wrist_flex.pos", "arm_wrist_roll.pos", "arm_gripper.pos")
BASE_KEYS = ("x.vel", "y.vel", "theta.vel")


@dataclass(frozen=True)
class _ObservationSnapshot:
    sampled_at: float
    observation: RobotObservation
    timing: dict | None


class LeKiwiClient(Robot):
    config_class = LeKiwiClientConfig
    name = "lekiwi_client"

    def __init__(self, config: LeKiwiClientConfig) -> None:
        require_package("pyzmq", extra="lekiwi", import_name="zmq")
        self._zmq = zmq
        super().__init__(config)
        self.config = config
        self.id = config.id
        self.robot_type = config.type
        for name in ("arm_only", "keyboard_invert_strafe"):
            if not isinstance(getattr(config, name), bool):
                raise ValueError(f"{name} must be a boolean")
        self._base_action_provider: Callable[[], dict[str, float]] | None = None
        self._stop_requested: Callable[[], bool] | None = None
        self._retire_before: float | None = None
        for name in ("observation_timeout_s", "command_timeout_s"):
            timeout = getattr(config, name)
            if isinstance(timeout, bool) or not isinstance(timeout, (int, float)) or not math.isfinite(timeout) or timeout <= 0:
                raise ValueError(f"{name} must be finite and positive")

        depth_cameras = [name for name, cfg in config.cameras.items() if getattr(cfg, "use_depth", False)]
        if depth_cameras:
            raise NotImplementedError(
                f"Depth cameras are not supported on LeKiwi (got depth-enabled cameras: {depth_cameras}). "
                "The host/client transport only carries color frames."
            )

        self.remote_ip = config.remote_ip
        self.port_zmq_cmd = config.port_zmq_cmd
        self.port_zmq_observations = config.port_zmq_observations

        self.teleop_keys = config.teleop_keys

        self.polling_timeout_ms = config.polling_timeout_ms
        self.connect_timeout_s = config.connect_timeout_s

        self.zmq_context: zmq.Context | None = None
        self.zmq_cmd_socket: zmq.Socket | None = None
        self.zmq_observation_socket: zmq.Socket | None = None

        self._observation: _ObservationSnapshot | None = None
        self._observation_lock = Lock()

        # Define three speed levels and a current index
        self.speed_levels = [
            {"xy": 0.1, "theta": 30},  # slow
            {"xy": 0.2, "theta": 60},  # medium
            {"xy": 0.3, "theta": 90},  # fast
        ]
        self.speed_index = 0  # Start at slow
        self._speed_up_held = self._speed_down_held = False

        self._is_connected = False
        self.logs: dict[str, float] = {}

    @cached_property
    def _state_ft(self) -> dict[str, type]:
        return dict.fromkeys(ARM_KEYS if self.config.arm_only else ARM_KEYS + BASE_KEYS, float)

    @cached_property
    def _state_order(self) -> tuple[str, ...]:
        return tuple(self._state_ft.keys())

    @cached_property
    def _cameras_ft(self) -> dict[str, tuple]:
        return {name: (cfg.height, cfg.width, 3) for name, cfg in self.config.cameras.items()}

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        return {**self._state_ft, **self._cameras_ft}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return self._state_ft

    @property
    def is_connected(self) -> bool:
        return self._is_connected

    @property
    def is_calibrated(self) -> bool:
        # Calibration lives on the host; the client has nothing to calibrate.
        return True

    @property
    def last_observation_at(self) -> float:
        """Oldest source start in the last complete packet, including queue/encoding age."""
        snapshot = self._observation
        return snapshot.sampled_at if snapshot is not None else float("-inf")

    @check_if_already_connected
    def connect(self) -> None:
        """Establishes ZMQ sockets with the remote mobile robot"""

        zmq = self._zmq
        self.zmq_context = zmq.Context()
        self._observation = None
        try:
            self.zmq_cmd_socket = self.zmq_context.socket(zmq.PUSH)
            self.zmq_cmd_socket.setsockopt(zmq.LINGER, 0)
            self.zmq_cmd_socket.setsockopt(zmq.CONFLATE, 1)
            self.zmq_cmd_socket.setsockopt(zmq.IMMEDIATE, 1)
            self.zmq_cmd_socket.connect(f"tcp://{self.remote_ip}:{self.port_zmq_cmd}")
            self.zmq_observation_socket = self.zmq_context.socket(zmq.PULL)
            self.zmq_observation_socket.setsockopt(zmq.LINGER, 0)
            # CONFLATE cannot handle multipart; drain a small receive queue to its newest packet.
            self.zmq_observation_socket.setsockopt(zmq.RCVHWM, 2)
            self.zmq_observation_socket.connect(f"tcp://{self.remote_ip}:{self.port_zmq_observations}")
            deadline = time.monotonic() + self.connect_timeout_s
            while time.monotonic() < deadline:
                try:
                    self._get_data()
                except DeviceNotConnectedError:
                    continue
                break
            else:
                raise DeviceNotConnectedError("Timed out waiting for a complete, fresh LeKiwi observation")
        except BaseException:
            self._close_transport()
            raise

        self._is_connected = True

    def calibrate(self) -> None:
        pass

    def _poll_and_get_latest_message(self) -> list[bytes] | None:
        """Polls the ZMQ socket for a limited time and returns the latest message's frames."""
        if self.zmq_observation_socket is None:
            raise DeviceNotConnectedError(f"{self} observation socket is not initialized")

        zmq = self._zmq
        poller = zmq.Poller()
        poller.register(self.zmq_observation_socket, zmq.POLLIN)

        socks = dict(poller.poll(self.polling_timeout_ms))

        if self.zmq_observation_socket not in socks:
            logging.info("No new data available within timeout.")
            return None

        last_msg = None
        for _ in range(16):
            try:
                msg = self.zmq_observation_socket.recv_multipart(zmq.NOBLOCK)
                last_msg = msg
            except zmq.Again:
                break

        if last_msg is None:
            logging.warning("Poller indicated data, but failed to retrieve message.")

        return last_msg

    def _parse_observation(self, frames: list[bytes]) -> tuple[RobotObservation, list[str]] | None:
        """Parses a multipart observation: JSON header + one raw JPEG frame per camera."""
        try:
            if not frames:
                raise ValueError("Empty observation")
            header = json.loads(frames[0])
            if not isinstance(header, dict):
                raise ValueError("Observation header must be an object")
            cam_names = header.pop("_cams")
            if (not isinstance(cam_names, list)
                    or any(not isinstance(name, str) or not name for name in cam_names)
                    or len(set(cam_names)) != len(cam_names)
                    or len(frames) != len(cam_names) + 1):
                raise ValueError("Invalid camera list or multipart frame count")
            observation: RobotObservation = header
            for cam_name, jpeg in zip(cam_names, frames[1:], strict=True):
                if cam_name in header or cam_name in {"_cams", OBS_STATE}:
                    raise ValueError(f"Reserved LeKiwi camera name: {cam_name}")
                observation[cam_name] = jpeg
            return observation, cam_names
        except (KeyError, ValueError, TypeError) as e:
            logging.error(f"Error decoding observation: {e}")
            return None

    def _decode_image(self, jpeg: bytes) -> np.ndarray | None:
        """Decodes a raw JPEG buffer to an OpenCV image."""
        if not jpeg:
            return None
        frame = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if frame is None:
            logging.warning("cv2.imdecode returned None for an image.")
        return frame

    def _remote_state_from_obs(
        self, observation: RobotObservation
    ) -> tuple[dict[str, np.ndarray], RobotObservation]:
        """Extracts frames, and state from the parsed observation."""

        flat_state = {}
        for key in ARM_KEYS + BASE_KEYS:
            value = observation[key]
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(f"Invalid feedback: {key}")
            flat_state[key] = float(value)
        if not 0 <= flat_state["arm_gripper.pos"] <= 100:
            raise ValueError("Gripper feedback must be in [0,100]")

        state_vec = np.array([flat_state[key] for key in self._state_order], dtype=np.float32)

        obs_dict: RobotObservation = {**{key: flat_state[key] for key in self._state_order}, OBS_STATE: state_vec}

        # Decode images
        current_frames: dict[str, np.ndarray] = {}
        for cam_name in self._cameras_ft:
            if cam_name not in observation:
                raise ValueError(f"Missing configured camera: {cam_name}")
            frame = self._decode_image(observation[cam_name])
            if frame is None or frame.shape != self._cameras_ft[cam_name]:
                raise ValueError(f"Invalid configured camera image shape: {cam_name}")
            current_frames[cam_name] = frame

        return current_frames, obs_dict

    def _get_data(self) -> _ObservationSnapshot:
        """Poll for a complete packet, falling back to the last snapshot while it is fresh."""
        with self._observation_lock:
            latest_frames = self._poll_and_get_latest_message()
            packet = self._parse_observation(latest_frames) if latest_frames is not None else None
            if packet is not None:
                observation, camera_names = packet
                try:
                    timeout = self.config.observation_timeout_s
                    sampled_at = source_time(observation, timeout)
                    new_frames, new_state = self._remote_state_from_obs(observation)
                    meta = observation["_lekiwi"]
                    timing = None
                    if "timing" in meta:
                        timing = meta["timing"]
                        validate_observation_timing(timing, camera_names, sampled_at, time.monotonic())
                        prior = self._observation
                        if prior is not None and sampled_at > prior.sampled_at and prior.timing is not None:
                            validate_source_progress(timing, prior.timing)
                    ready_at = time.monotonic()
                    source_time(observation, timeout, ready_at)
                    if timing is not None:
                        timing = timing | {"client_ready_at_s": ready_at}
                except Exception as error:
                    logging.error(f"Error processing observation data: {error}")
                else:
                    if sampled_at > self.last_observation_at:
                        self._observation = _ObservationSnapshot(sampled_at, new_state | new_frames, timing)

            snapshot = self._observation
            if snapshot is None:
                raise DeviceNotConnectedError("LeKiwi observation timeout: no complete initial observation")
            age = time.monotonic() - snapshot.sampled_at
            if not math.isfinite(age) or age > self.config.observation_timeout_s:
                raise DeviceNotConnectedError(
                    f"LeKiwi observation timeout: last complete observation is {age:.3f}s old "
                    f"(limit {self.config.observation_timeout_s:.3f}s)"
                )
            return snapshot

    @check_if_not_connected
    def get_observation(self) -> RobotObservation:
        """
        Capture observations from the remote robot: current follower arm positions,
        present wheel speeds (converted to body-frame velocities: x, y, theta),
        and a camera frame. Receives over ZMQ, translate to body-frame vel
        """

        return deepcopy(self._get_data().observation)

    @check_if_not_connected
    def get_observation_with_timing(self) -> tuple[RobotObservation, dict]:
        """Return a complete observation and its source metadata in the same software clock domain."""
        require_verified_clock()
        snapshot = self._get_data()
        if snapshot.timing is None:
            raise DeviceNotConnectedError("LeKiwi observation lacks source timing metadata")
        if set(snapshot.timing["cameras"]) != set(self._cameras_ft):
            raise DeviceNotConnectedError("LeKiwi observation timing requires a matching camera configuration")
        return deepcopy(snapshot.observation), deepcopy(snapshot.timing)

    def _from_keyboard_to_base_action(self, pressed_keys: np.ndarray):
        up_key = self.teleop_keys["speed_up"]
        up = up_key in pressed_keys or (up_key == "+" and "=" in pressed_keys)
        down = self.teleop_keys["speed_down"] in pressed_keys
        if up and not self._speed_up_held:
            self.speed_index = min(self.speed_index + 1, len(self.speed_levels) - 1)
        if down and not self._speed_down_held:
            self.speed_index = max(self.speed_index - 1, 0)
        self._speed_up_held, self._speed_down_held = up, down
        speed_setting = self.speed_levels[self.speed_index]
        xy_speed = speed_setting["xy"]  # e.g. 0.1, 0.25, or 0.4
        theta_speed = speed_setting["theta"]  # e.g. 30, 60, or 90

        x_cmd = 0.0  # m/s forward/backward
        y_cmd = 0.0  # m/s lateral
        theta_cmd = 0.0  # deg/s rotation

        if self.teleop_keys["forward"] in pressed_keys:
            x_cmd += xy_speed
        if self.teleop_keys["backward"] in pressed_keys:
            x_cmd -= xy_speed
        if self.teleop_keys["left"] in pressed_keys:
            y_cmd += xy_speed
        if self.teleop_keys["right"] in pressed_keys:
            y_cmd -= xy_speed
        if self.teleop_keys["rotate_left"] in pressed_keys:
            theta_cmd += theta_speed
        if self.teleop_keys["rotate_right"] in pressed_keys:
            theta_cmd -= theta_speed
        return {
            "x.vel": x_cmd,
            "y.vel": -y_cmd if self.config.keyboard_invert_strafe else y_cmd,
            "theta.vel": theta_cmd,
        }

    def configure(self) -> None:
        pass

    def set_base_action_provider(
        self,
        provider: Callable[[], dict[str, float]] | None,
        *,
        stop_requested: Callable[[], bool] | None = None,
    ) -> None:
        """Inject keyboard input and a final dispatch guard for an arm-only rollout.

        Clearing both before teardown allows configured homing with zero base input.
        """
        if provider is not None and (not self.config.arm_only or not callable(provider)):
            raise ValueError("A callable base provider requires an arm_only client")
        if stop_requested is not None and (not self.config.arm_only or not callable(stop_requested)):
            raise ValueError("A callable stop guard requires an arm_only client")
        self._base_action_provider = provider
        self._stop_requested = stop_requested

    @check_if_not_connected
    def stop_base(self) -> None:
        """Send zero wheel velocities without authorizing another arm target."""
        if self.zmq_cmd_socket is None:
            raise DeviceNotConnectedError(f"{self} command socket is not initialized")
        # Keep the source stop time even if the socket would block or a
        # newer motion envelope replaces this one in a conflating queue.
        self._retire_before = time.monotonic()
        packet = command_packet(
            dict.fromkeys(BASE_KEYS, 0.0), self._retire_before, max_age=self.config.command_timeout_s,
            retire_before=self._retire_before,
        )
        self.zmq_cmd_socket.send_string(json.dumps(packet, allow_nan=False), flags=self._zmq.NOBLOCK)

    @check_if_not_connected
    def send_action(self, action: RobotAction, *, sampled_at: float | None = None) -> RobotAction:
        """Command lekiwi to move to a target joint configuration. Translates to motor space + sends over ZMQ

        Args:
            action (RobotAction): array containing the goal positions for the motors.
        Raises:
            RobotDeviceNotConnectedError: if robot is not connected.

        Returns:
            np.ndarray: the action sent to the motors, potentially clipped.
        """

        sent_action, _ = self._send_action(action, sampled_at)
        return sent_action

    @check_if_not_connected
    def send_action_with_timing(
        self, action: RobotAction, *, sampled_at: float | None = None
    ) -> tuple[RobotAction, dict]:
        """Return an action and the local socket submission interval after a successful send."""
        require_verified_clock()
        return self._send_action(action, sampled_at)

    def _send_action(self, action: RobotAction, sampled_at: float | None) -> tuple[RobotAction, dict]:
        sampled_at = time.monotonic() if sampled_at is None else sampled_at

        # Action values may be torch tensors (e.g. replayed from a dataset) or numpy
        # scalars; json.dumps only serializes Python primitives, so coerce each value to a
        # plain float before sending.
        if self.config.arm_only and set(action) != set(ARM_KEYS):
            raise ValueError("Arm-only policy actions require exactly six arm positions; base is keyboard-controlled")
        if any(isinstance(value, bool) for value in action.values()):
            raise ValueError("Action values must be finite numbers")
        action = {key: float(value) for key, value in action.items()}
        if not all(math.isfinite(value) for value in action.values()):
            raise ValueError("Action values must be finite numbers")
        physical_action = action
        if self.config.arm_only:
            if not 0 <= action["arm_gripper.pos"] <= 100:
                raise ValueError("Gripper target must be in [0,100]")
            base = dict.fromkeys(BASE_KEYS, 0.0)
            if self._base_action_provider is not None:
                base = self._base_action_provider()
                if not isinstance(base, dict) or set(base) != set(BASE_KEYS):
                    raise ValueError("Keyboard base provider must return exactly three velocity keys")
                if any(isinstance(value, bool) for value in base.values()):
                    raise ValueError("Keyboard base velocities must be finite numbers")
                base = {key: float(value) for key, value in base.items()}
                if not all(math.isfinite(value) for value in base.values()):
                    raise ValueError("Keyboard base velocities must be finite numbers")
            physical_action = action | base
        if self.zmq_cmd_socket is None:
            raise DeviceNotConnectedError(f"{self} command socket is not initialized")
        if self._stop_requested is not None and self._stop_requested():
            raise ActionDispatchCancelled
        feedback_deadline = self.last_observation_at + self.config.observation_timeout_s
        now = time.monotonic()
        if not now < feedback_deadline:
            raise DeviceNotConnectedError("LeKiwi cannot dispatch motion with stale feedback")
        packet = command_packet(
            physical_action, sampled_at, max_age=self.config.command_timeout_s, expires_at=feedback_deadline,
            retire_before=self._retire_before,
        )
        unpack_command(packet, self.config.command_timeout_s, now)
        body = json.dumps(packet, allow_nan=False)
        # Keyboard input can request stop while the command is being prepared.
        if self._stop_requested is not None and self._stop_requested():
            raise ActionDispatchCancelled
        submit_start = time.monotonic()
        self.zmq_cmd_socket.send_string(body, flags=self._zmq.NOBLOCK)  # action is in motor space
        submit_end = time.monotonic()

        # TODO(Steven): Remove the np conversion when it is possible to record a non-numpy array value
        actions = np.array([action.get(k, 0.0) for k in self._state_order], dtype=np.float32)

        action_sent = {key: actions[i] for i, key in enumerate(self._state_order)}
        action_sent[ACTION] = actions
        return action_sent, action_timing(sampled_at, submit_start, submit_end)

    @check_if_not_connected
    def disconnect(self) -> None:
        """Cleans ZMQ comms"""
        self._close_transport()

    def _close_transport(self) -> None:
        """Also valid after partial connection; queued commands cannot delay cleanup."""
        for socket in (self.zmq_observation_socket, self.zmq_cmd_socket):
            if socket is not None:
                socket.close(linger=0)
        if self.zmq_context is not None:
            self.zmq_context.term()
        self.zmq_observation_socket = self.zmq_cmd_socket = self.zmq_context = None
        self._is_connected = False
        self._observation = None
