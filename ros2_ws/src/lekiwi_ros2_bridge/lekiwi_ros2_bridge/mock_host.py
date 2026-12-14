"""Synthetic host using the timestamped LeKiwi wire protocol."""

import json
import signal
import time

import cv2
import numpy as np
import zmq

from .core import KEYS, POSITION_KEYS, VELOCITY_KEYS, finite
from .freshness import stamp, unpack_command


ZERO_BASE = dict.fromkeys(VELOCITY_KEYS, 0.0)
WRIST = "arm_wrist_roll.pos"


class MockMotion:
    def __init__(self, now):
        self.state = dict.fromkeys(KEYS, 0.0) | {"arm_gripper.pos": 50.0}
        self.updated_at = now
        self.base_deadline = now
        self.stop_at = float("-inf")
        self.wrist = None

    def advance(self, now):
        if self.wrist is not None:
            target, deadline = self.wrist
            dt = max(0.0, min(now, deadline) - self.updated_at)
            present = self.state[WRIST]
            error = (target - present + 180) % 360 - 180
            speed = min(80.0, abs(error) * 5.0) if abs(error) >= 1.0 else 0.0
            direction = -1.0 if error < 0 else 1.0
            self.state[WRIST] = (present + direction * min(abs(error), speed * dt) + 180) % 360 - 180
            if now >= deadline:
                self.wrist = None
        if now >= self.base_deadline:
            self.state.update(ZERO_BASE)
        self.updated_at = now

    def apply(self, packet, now):
        self.advance(now)
        data, sampled_at = unpack_command(packet, 0.3, now)
        action = {key: finite(value) for key, value in data.items()}
        if not action or action.keys() - set(KEYS):
            raise ValueError("Invalid mock LeKiwi action keys")
        if "arm_gripper.pos" in action and not 0 <= action["arm_gripper.pos"] <= 100:
            raise ValueError("Invalid mock gripper target")
        base = {key: action[key] for key in VELOCITY_KEYS if key in action}
        if base and base.keys() != ZERO_BASE.keys():
            raise ValueError("Expected all three mock base velocities")
        deadline = min(sampled_at + 0.3, packet["_lekiwi"]["expires_at"])
        retire_before = packet["_lekiwi"].get("retire_before")
        if action == ZERO_BASE:
            self.stop_at = max(self.stop_at, sampled_at if retire_before is None else retire_before)
            self.wrist = None
        else:
            if retire_before is not None and retire_before > self.stop_at:
                self.stop_at = retire_before
                self.wrist = None
                self.state.update(ZERO_BASE)
            if sampled_at <= self.stop_at:
                raise ValueError("Mock command was sampled before the last stop")
        if base:
            self.state.update(base)
            self.base_deadline = deadline
        for key in POSITION_KEYS:
            if key in action:
                if key == WRIST:
                    self.wrist = action[key], deadline
                else:
                    self.state[key] = action[key]


def main():
    stopped = False

    def stop(*_):
        nonlocal stopped
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    ctx = zmq.Context()
    command, observation = ctx.socket(zmq.PULL), ctx.socket(zmq.PUSH)
    try:
        command.setsockopt(zmq.CONFLATE, 1)
        observation.setsockopt(zmq.SNDHWM, 2)
        command.bind("tcp://127.0.0.1:5655")
        observation.bind("tcp://127.0.0.1:5656")
        robot = MockMotion(time.monotonic())
        images = []
        for height, width in ((480, 640), (640, 480)):
            rgb = np.zeros((height, width, 3), dtype=np.uint8)
            rgb[:, :, 0] = 180
            rgb[:, :width // 2, 1] = 100
            images.append(cv2.imencode(".jpg", rgb)[1].tobytes())

        while not stopped:
            now = time.monotonic()
            try:
                robot.apply(command.recv_json(zmq.NOBLOCK), now)
            except (zmq.Again, ValueError):
                robot.advance(now)
            try:
                header = robot.state | {"_cams": ["front", "wrist"], "_lekiwi": stamp(now)}
                observation.send_multipart([json.dumps(header).encode(), *images], zmq.NOBLOCK)
            except zmq.Again:
                pass
            time.sleep(1.0 / 30.0)
    finally:
        ctx.destroy(linger=0)
