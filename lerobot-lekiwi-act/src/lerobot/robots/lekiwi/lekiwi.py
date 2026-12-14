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

import logging
import math
from contextlib import ExitStack
import time
from functools import cached_property
from typing import Any

import numpy as np

from lerobot.cameras import make_cameras_from_configs
from lerobot.lerobot_types import RobotAction, RobotObservation
from lerobot.motors import Motor, MotorCalibration, MotorNormMode, SerialMotorsBus
from lerobot.utils.decorators import check_if_already_connected, check_if_not_connected

from ..robot import Robot
from ..utils import ensure_safe_goal_position
from .config_lekiwi import LeKiwiConfig
from .timing import observation_timing

BASE_KEYS = ("x.vel", "y.vel", "theta.vel")
WRIST_ROLL = "arm_wrist_roll"

logger = logging.getLogger(__name__)


class LeKiwi(Robot):
    """
    The robot includes a three omniwheel mobile base and a remote follower arm.
    The leader arm is connected locally (on the laptop) and its joint positions are recorded and then
    forwarded to the remote follower arm (after applying a safety clamp).
    In parallel, keyboard teleoperation is used to generate raw velocity commands for the wheels.
    """

    config_class = LeKiwiConfig
    name = "lekiwi"

    def __init__(self, config: LeKiwiConfig):
        for name in ("use_base", "use_degrees", "disable_torque_on_disconnect"):
            if not isinstance(getattr(config, name), bool):
                raise ValueError(f"{name} must be a boolean")
        for name in ("arm_velocity_kp", "arm_velocity_max_deg_s"):
            value = getattr(config, name)
            if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        if config.arm_velocity_max_deg_s > 80:
            raise ValueError("arm_velocity_max_deg_s must be at most 80")
        velocity_joints = config.arm_velocity_joints
        if (
            not isinstance(velocity_joints, (list, tuple))
            or tuple(velocity_joints) not in ((), (WRIST_ROLL,))
            or (velocity_joints and not config.use_degrees)
        ):
            raise ValueError("arm_velocity_joints may enable only arm_wrist_roll in degree mode")
        super().__init__(config)
        self.config = config
        norm_mode_body = MotorNormMode.DEGREES if config.use_degrees else MotorNormMode.RANGE_M100_100
        motors = {
            # arm
            "arm_shoulder_pan": Motor(1, "sts3215", norm_mode_body),
            "arm_shoulder_lift": Motor(2, "sts3215", norm_mode_body),
            "arm_elbow_flex": Motor(3, "sts3215", norm_mode_body),
            "arm_wrist_flex": Motor(4, "sts3215", norm_mode_body),
            "arm_wrist_roll": Motor(5, "sts3215", norm_mode_body),
            "arm_gripper": Motor(6, "sts3215", MotorNormMode.RANGE_0_100),
        }
        if config.use_base:
            motors.update(
                {
                    # base
                    "base_left_wheel": Motor(7, "sts3215", MotorNormMode.RANGE_M100_100),
                    "base_back_wheel": Motor(8, "sts3215", MotorNormMode.RANGE_M100_100),
                    "base_right_wheel": Motor(9, "sts3215", MotorNormMode.RANGE_M100_100),
                }
            )
        self.arm_velocity_motors = tuple(velocity_joints)
        self.calibration = {name: item for name, item in self.calibration.items() if name in motors}
        self._velocity_mode_pending = set()
        self._confirmed_arm_holds = set()
        self._confirmed_zero_velocity = set()
        self._stop_fault = False

        self.bus = SerialMotorsBus(
            port=self.config.port,
            motors=motors,
            calibration=self.calibration,
        )
        self.arm_motors = [motor for motor in self.bus.motors if motor.startswith("arm")]
        self.base_motors = [motor for motor in self.bus.motors if motor.startswith("base")]
        depth_cameras = [name for name, cfg in config.cameras.items() if getattr(cfg, "use_depth", False)]
        if depth_cameras:
            raise NotImplementedError(
                f"Depth cameras are not supported on LeKiwi (got depth-enabled cameras: {depth_cameras}). "
                "The host/client transport only carries color frames."
            )
        self.cameras = make_cameras_from_configs(config.cameras)

    @property
    def _state_ft(self) -> dict[str, type]:
        return dict.fromkeys(
            (
                "arm_shoulder_pan.pos",
                "arm_shoulder_lift.pos",
                "arm_elbow_flex.pos",
                "arm_wrist_flex.pos",
                "arm_wrist_roll.pos",
                "arm_gripper.pos",
                "x.vel",
                "y.vel",
                "theta.vel",
            ),
            float,
        )

    @property
    def _cameras_ft(self) -> dict[str, tuple]:
        return {
            cam: (self.config.cameras[cam].height, self.config.cameras[cam].width, 3) for cam in self.cameras
        }

    @cached_property
    def observation_features(self) -> dict[str, type | tuple]:
        return {**self._state_ft, **self._cameras_ft}

    @cached_property
    def action_features(self) -> dict[str, type]:
        return self._state_ft

    @property
    def is_connected(self) -> bool:
        return self.bus.is_connected and all(cam.is_connected for cam in self.cameras.values())

    @check_if_already_connected
    def connect(self, calibrate: bool = True, *, allow_calibration_prompt: bool = True) -> None:
        try:
            self.bus.connect()
            if calibrate and not self.is_calibrated:
                if not allow_calibration_prompt:
                    raise RuntimeError("Robot calibration differs from the bus; calibrate before starting the host")
                self.calibrate()
            self.configure()
            if calibrate:
                for cam in self.cameras.values():
                    cam.connect()
        except BaseException:
            try:
                self._close(force_torque_off=True)
            except Exception:
                logger.exception("Failed to clean up after LeKiwi connection failure")
            raise
        logger.info("%s connected.", self)

    @property
    def is_calibrated(self) -> bool:
        return self.bus.is_calibrated

    def calibrate(self) -> None:
        if self._keep_calibration_file(self.bus):
            return

        arm_calibration = self.bus.record_calibration(
            "position", full_turn_motors=["arm_wrist_roll"], motors=self.arm_motors
        )
        # The wheels turn endlessly: no homing, the whole encoder.
        wheels_calibration = {
            name: MotorCalibration(
                id=motor.id,
                drive_mode=0,
                homing_offset=0,
                range_min=0,
                range_max=self.bus.resolution(motor.model) - 1,
            )
            for name, motor in self.bus.motors.items()
            if name in self.base_motors
        }
        self.calibration = arm_calibration | wheels_calibration
        self.bus.write_calibration(self.calibration)
        self._save_calibration()
        print("Calibration saved to", self.calibration_fpath)

    def configure(self):
        self._confirmed_arm_holds.clear()
        self._confirmed_zero_velocity.clear()
        self._stop_fault = False
        self.bus.disable_torque()
        self.bus.configure_motors()
        present = self.bus.sync_read(
            "Present_Position", self.arm_motors, normalize=False, num_retry=self.config.num_read_retries
        )
        for name in self.arm_motors:
            self.bus.set_operating_mode("position", name)
            self.bus.write("P_Coefficient", name, 16)
            self.bus.write("I_Coefficient", name, 0)
            self.bus.write("D_Coefficient", name, 32)
            self._write_confirmed_goal("Goal_Position", name, present[name])
            self._confirmed_arm_holds.add(name)

        for name in self.arm_velocity_motors:
            # Record the rollback before touching the mode register: a write can
            # reach the servo before an acknowledgement is lost.
            self._velocity_mode_pending.add(name)
            self._confirmed_arm_holds.discard(name)
            self.bus.set_operating_mode("velocity", name)
            self._zero_velocity(name)
        for name in self.base_motors:
            self.bus.set_operating_mode("velocity", name)
            self._zero_velocity(name)

        self.bus.enable_torque()

    def setup_motors(self) -> None:
        self.bus.setup_motors([*reversed(self.arm_motors), *reversed(self.base_motors)])

    @staticmethod
    def _degps_to_raw(degps: float) -> int:
        steps_per_deg = 4096.0 / 360.0
        speed_in_steps = degps * steps_per_deg
        speed_int = int(round(speed_in_steps))
        # Goal_Velocity is sign-magnitude with the sign on bit 15: at most 32767 either way.
        return max(-0x7FFF, min(0x7FFF, speed_int))

    @staticmethod
    def _raw_to_degps(raw_speed: int) -> float:
        steps_per_deg = 4096.0 / 360.0
        magnitude = raw_speed
        degps = magnitude / steps_per_deg
        return degps

    def _body_to_wheel_raw(
        self,
        x: float,
        y: float,
        theta: float,
        wheel_radius: float = 0.05,
        base_radius: float = 0.125,
        max_raw: int = 3000,
    ) -> dict:
        """
        Convert desired body-frame velocities into wheel raw commands.

        Parameters:
          x_cmd      : Linear velocity in x (m/s).
          y_cmd      : Linear velocity in y (m/s).
          theta_cmd  : Rotational velocity (deg/s).
          wheel_radius: Radius of each wheel (meters).
          base_radius : Distance from the center of rotation to each wheel (meters).
          max_raw    : Maximum allowed raw command (ticks) per wheel.

        Returns:
          A dictionary with wheel raw commands:
             {"base_left_wheel": value, "base_back_wheel": value, "base_right_wheel": value}.

        Notes:
          - Internally, the method converts theta_cmd to rad/s for the kinematics.
          - The raw command is computed from the wheels angular speed in deg/s
            using _degps_to_raw(). If any command exceeds max_raw, all commands
            are scaled down proportionally.
        """
        # Convert rotational velocity from deg/s to rad/s.
        theta_rad = theta * (np.pi / 180.0)
        # Create the body velocity vector [x, y, theta_rad].
        velocity_vector = np.array([x, y, theta_rad])

        # Define the wheel mounting angles with a -90° offset.
        angles = np.radians(np.array([240, 0, 120]) - 90)
        # Build the kinematic matrix: each row maps body velocities to a wheel’s linear speed.
        # The third column (base_radius) accounts for the effect of rotation.
        m = np.array([[np.cos(a), np.sin(a), base_radius] for a in angles])

        # Compute each wheel’s linear speed (m/s) and then its angular speed (rad/s).
        wheel_linear_speeds = m.dot(velocity_vector)
        wheel_angular_speeds = wheel_linear_speeds / wheel_radius

        # Convert wheel angular speeds from rad/s to deg/s.
        wheel_degps = wheel_angular_speeds * (180.0 / np.pi)

        # Scaling
        steps_per_deg = 4096.0 / 360.0
        raw_floats = [abs(degps) * steps_per_deg for degps in wheel_degps]
        max_raw_computed = max(raw_floats)
        if max_raw_computed > max_raw:
            scale = max_raw / max_raw_computed
            wheel_degps = wheel_degps * scale

        # Convert each wheel’s angular speed (deg/s) to a raw integer.
        wheel_raw = [self._degps_to_raw(deg) for deg in wheel_degps]

        return {
            "base_left_wheel": wheel_raw[0],
            "base_back_wheel": wheel_raw[1],
            "base_right_wheel": wheel_raw[2],
        }

    def _wheel_raw_to_body(
        self,
        left_wheel_speed,
        back_wheel_speed,
        right_wheel_speed,
        wheel_radius: float = 0.05,
        base_radius: float = 0.125,
    ) -> dict[str, Any]:
        """
        Convert wheel raw command feedback back into body-frame velocities.

        Parameters:
          wheel_raw   : Vector with raw wheel commands ("base_left_wheel", "base_back_wheel", "base_right_wheel").
          wheel_radius: Radius of each wheel (meters).
          base_radius : Distance from the robot center to each wheel (meters).

        Returns:
          A dict (x.vel, y.vel, theta.vel) all in m/s
        """

        # Convert each raw command back to an angular speed in deg/s.
        wheel_degps = np.array(
            [
                self._raw_to_degps(left_wheel_speed),
                self._raw_to_degps(back_wheel_speed),
                self._raw_to_degps(right_wheel_speed),
            ]
        )

        # Convert from deg/s to rad/s.
        wheel_radps = wheel_degps * (np.pi / 180.0)
        # Compute each wheel’s linear speed (m/s) from its angular speed.
        wheel_linear_speeds = wheel_radps * wheel_radius

        # Define the wheel mounting angles with a -90° offset.
        angles = np.radians(np.array([240, 0, 120]) - 90)
        m = np.array([[np.cos(a), np.sin(a), base_radius] for a in angles])

        # Solve the inverse kinematics: body_velocity = M⁻¹ · wheel_linear_speeds.
        m_inv = np.linalg.inv(m)
        velocity_vector = m_inv.dot(wheel_linear_speeds)
        x, y, theta_rad = velocity_vector
        theta = theta_rad * (180.0 / np.pi)
        return {
            "x.vel": x,
            "y.vel": y,
            "theta.vel": theta,
        }  # m/s and deg/s

    def _read_state(self) -> tuple[RobotObservation, dict[str, float]]:
        # Read actuators position for arm and vel for base
        read_start = time.monotonic()
        arm_pos = self.bus.sync_read(
            "Present_Position", self.arm_motors, num_retry=self.config.num_read_retries
        )
        read_end = time.monotonic()
        if self.base_motors:
            base_wheel_vel = self.bus.sync_read(
                "Present_Velocity", self.base_motors, num_retry=self.config.num_read_retries
            )
            base_vel = self._wheel_raw_to_body(
                base_wheel_vel["base_left_wheel"],
                base_wheel_vel["base_back_wheel"],
                base_wheel_vel["base_right_wheel"],
            )
        else:
            base_vel = {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}

        arm_state = {f"{k}.pos": v for k, v in arm_pos.items()}

        obs_dict = {**arm_state, **base_vel}

        dt_ms = (time.monotonic() - read_start) * 1e3
        logger.debug(f"{self} read state: {dt_ms:.1f}ms")
        return obs_dict, {"read_start_s": read_start, "read_end_s": read_end}

    @check_if_not_connected
    def get_observation(self, *, include_cameras: bool = True) -> RobotObservation:
        obs_dict, _ = self._read_state()
        if include_cameras:
            for cam_key, cam in self.cameras.items():
                obs_dict[cam_key] = cam.read_latest()

        return obs_dict

    @check_if_not_connected
    def get_observation_with_timing(self, *, include_cameras: bool = True) -> tuple[RobotObservation, dict]:
        """Capture feedback with its arm read and optional software camera retrieval intervals."""
        obs_dict, arm_timing = self._read_state()
        camera_timing = {}
        if include_cameras:
            for name, camera in self.cameras.items():
                obs_dict[name], camera_timing[name] = camera.read_latest_with_timing()
        return obs_dict, observation_timing(arm_timing, camera_timing)

    @check_if_not_connected
    def send_action(self, action: RobotAction, *, expires_at: float = float("inf")) -> RobotAction:
        """Apply position-shaped joint targets with optional independent base velocities."""
        arm_keys = {f"{name}.pos" for name in self.arm_motors}
        if not action or action.keys() - (arm_keys | set(BASE_KEYS)):
            raise ValueError("Invalid LeKiwi action keys")
        if any(isinstance(value, bool) or not math.isfinite(value) for value in action.values()):
            raise ValueError("LeKiwi action values must be finite numbers")
        if "arm_gripper.pos" in action and not 0 <= action["arm_gripper.pos"] <= 100:
            raise ValueError("Gripper target must be in [0,100]")
        arm = {key: float(action[key]) for key in action if key in arm_keys}
        base = {key: float(action[key]) for key in BASE_KEYS if key in action}
        if base and len(base) != len(BASE_KEYS):
            raise ValueError("Expected all three base velocities")
        if base and not any(base.values()) and not arm:
            self.stop_motion()
            return base
        if self._stop_fault:
            self.stop_motion()
        try:
            return self._apply_action(arm, base, expires_at)
        except Exception:
            try:
                self.stop_motion()
            except Exception:
                logger.exception("LeKiwi motion stop failed after command error")
            raise

    def _apply_action(self, arm, base, expires_at):
        if base and not any(base.values()):
            # Stopping the base needs no arm feedback.
            self.stop_base()

        wrist_key = f"{WRIST_ROLL}.pos"
        use_wrist_velocity = wrist_key in arm and WRIST_ROLL in self.arm_velocity_motors
        max_step = self.config.max_relative_target
        step_goals = {
            key: value for key, value in arm.items()
            if max_step is not None and key.removesuffix(".pos") not in self.arm_velocity_motors
        }
        names = [key.removesuffix(".pos") for key in step_goals]
        if use_wrist_velocity:
            names.append(WRIST_ROLL)
        if names:
            present = self.bus.sync_read("Present_Position", names, num_retry=self.config.num_read_retries)
            if any(not math.isfinite(present[name]) for name in names):
                raise ValueError("Non-finite arm feedback")
        if step_goals:
            goal_present = {key: (value, present[key.removesuffix(".pos")]) for key, value in step_goals.items()}
            limits = (
                {key: max_step[key] for key in step_goals}
                if isinstance(max_step, dict)
                else float(max_step)
            )
            arm.update(ensure_safe_goal_position(goal_present, limits))

        velocities = {}
        if use_wrist_velocity:
            error = self._angle_error(arm[wrist_key], present[WRIST_ROLL])
            limit = self.config.arm_velocity_max_deg_s
            speed = 0.0 if abs(error) < 1.0 else self.config.arm_velocity_kp * error
            raw_limit = int(limit * 4096 / 360)
            velocities[WRIST_ROLL] = max(-raw_limit, min(raw_limit, self._degps_to_raw(speed)))
            arm[wrist_key] = self._angle_error(arm[wrist_key], 0)
        if self.base_motors and base and any(base.values()):
            velocities.update(self._body_to_wheel_raw(*(base[key] for key in BASE_KEYS)))

        positions = {
            key.removesuffix(".pos"): value for key, value in arm.items()
            if key.removesuffix(".pos") not in self.arm_velocity_motors
        }
        if positions:
            self._check_deadline(expires_at)
            self._confirmed_arm_holds.difference_update(positions)
            self.bus.sync_write("Goal_Position", positions)
        if velocities:
            self._check_deadline(expires_at)
            self._confirmed_zero_velocity.difference_update(velocities)
            self.bus.sync_write("Goal_Velocity", velocities, normalize=False)
        return arm | base

    @staticmethod
    def _angle_error(target, present):
        return (target - present + 180.0) % 360.0 - 180.0

    @staticmethod
    def _check_deadline(expires_at):
        if time.monotonic() >= expires_at:
            raise TimeoutError("LeKiwi command expired before motor write")

    def _write_confirmed_goal(self, register, name, value):
        self.bus.write(register, name, value, normalize=False, num_retry=2)
        if self.bus.read(register, name, normalize=False, num_retry=2) != value:
            raise RuntimeError(f"LeKiwi {register} readback differs on {name}")

    def _zero_velocity(self, name):
        if name not in self._confirmed_zero_velocity:
            self._write_confirmed_goal("Goal_Velocity", name, 0)
            self._confirmed_zero_velocity.add(name)

    def _stop_velocities(self, motors):
        failures = []
        for name in motors:
            try:
                self._zero_velocity(name)
            except (OSError, RuntimeError) as exc:
                failures.append((name, exc))
        return failures

    @staticmethod
    def _check_stop(failures):
        if failures:
            raise RuntimeError("Motion stop unconfirmed for " + ", ".join(name for name, _ in failures)) from failures[0][1]

    def stop_base(self):
        failures = self._stop_velocities(self.base_motors)
        if failures:
            self._stop_fault = True
        self._check_stop(failures)

    def stop_motion(self):
        """Retire all arm targets and stop wheels without relying on a cached observation."""
        failures = self._stop_velocities((*self.base_motors, *self.arm_velocity_motors))
        for name in self.arm_motors:
            if name in self.arm_velocity_motors or name in self._confirmed_arm_holds:
                continue
            try:
                position = self.bus.read("Present_Position", name, normalize=False, num_retry=2)
                self._write_confirmed_goal("Goal_Position", name, position)
            except (OSError, RuntimeError) as exc:
                failures.append((name, exc))
            else:
                self._confirmed_arm_holds.add(name)
        self._stop_fault = bool(failures)
        self._check_stop(failures)

    def _restore_position_mode(self, name, keep_torque):
        try:
            self._confirmed_zero_velocity.discard(name)
            self._zero_velocity(name)
        finally:
            self.bus.disable_torque([name], num_retry=2)
        present = self.bus.read("Present_Position", name, normalize=False, num_retry=2)
        self.bus.set_operating_mode("position", name)
        self._write_confirmed_goal("Goal_Position", name, present)
        if keep_torque:
            self.bus.enable_torque([name], num_retry=2)

    def _close(self, *, force_torque_off):
        keep_torque = not force_torque_off and not self.config.disable_torque_on_disconnect
        with ExitStack() as cleanup:
            for camera in self.cameras.values():
                if camera.is_connected or getattr(camera, "thread", None) is not None:
                    cleanup.callback(camera.disconnect)
            if self.bus.is_connected:
                try:
                    try:
                        if not force_torque_off:
                            self.stop_motion()
                    except Exception:
                        keep_torque = False
                        raise
                    finally:
                        for name in self._velocity_mode_pending:
                            self._restore_position_mode(name, keep_torque)
                except BaseException:
                    keep_torque = False
                    raise
                finally:
                    self.bus.disconnect(not keep_torque)
        self._velocity_mode_pending.clear()

    def disconnect(self):
        try:
            self._close(force_torque_off=False)
        finally:
            self._velocity_mode_pending.clear()
        logger.info("%s disconnected.", self)
