#!/usr/bin/env python3
"""使用标定映射直连主臂和 LeKiwi。按 Ctrl+C 停止。"""

import argparse
import json
import signal
import time
from contextlib import ExitStack
from pathlib import Path

from arm_mapping import ARM_POSITION_KEYS, ArmMapping, finite_float
from hardware_tools import connected_robot, load_config, make_leader, make_robot
from leader_setup import connected_leader

BASE_STOP = {"x.vel": 0.0, "y.vel": 0.0, "theta.vel": 0.0}


def _map_override(cfg, key, argument, extra=None):
    if argument:
        if argument.lstrip().startswith("{"):
            cfg[f"teleop_{key}_path"] = None
            cfg[f"_{key}_overrides"] = json.loads(argument)
        else:
            cfg[f"teleop_{key}_path"] = Path(argument).expanduser().resolve()
    if extra:
        cfg.setdefault(f"_{key}_overrides", {}).update(json.loads(extra))


def _require_feedback(robot):
    try:
        present = robot.bus.sync_read("Present_Position", robot.arm_motors)
        for key in ARM_POSITION_KEYS:
            finite_float(present[key.removesuffix(".pos")])
    except (OSError, ValueError, TypeError, KeyError) as error:
        raise RuntimeError("Cannot start direct teleoperation without complete follower position feedback") from error


def _interrupt(*_):
    raise KeyboardInterrupt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, help="Path to runtime.json")
    parser.add_argument("--rate", type=float, help="Control loop rate in Hz, defaults to control_hz")
    parser.add_argument("--max-step", type=float, help="Position target limit relative to fresh feedback; 0 disables it")
    parser.add_argument("--offset", help="Override the configured offset file with a file or JSON object")
    parser.add_argument("--offset-extra", help="JSON object with additional joint offset overrides")
    parser.add_argument("--scale", help="Override the configured scale file with a file or JSON object")
    parser.add_argument("--gripper-map", type=Path, help="Override the configured gripper interpolation file")
    args = parser.parse_args()

    cfg = load_config(args.config)
    _map_override(cfg, "offset", args.offset, args.offset_extra)
    _map_override(cfg, "scale", args.scale)
    if args.gripper_map is not None:
        cfg["teleop_gripper_map_path"] = args.gripper_map.expanduser().resolve()

    mapping = ArmMapping.from_config(cfg)
    rate = finite_float(args.rate if args.rate is not None else cfg.get("control_hz", 60))
    timeout = finite_float(cfg.get("command_timeout_s", 0.3))
    step = args.max_step if args.max_step is not None else cfg.get("max_relative_target_degrees", 10.0)
    if rate <= 0 or timeout <= 0:
        parser.error("control rate and command_timeout_s must be positive")
    if step is not None:
        step = finite_float(step)
        if step < 0:
            parser.error("--max-step must be nonnegative; use 0 to disable it")

    robot = make_robot(cfg, teleop=True, max_step=step or None)
    leader = make_leader(cfg)
    print("直连遥操作由本进程控制，ROS 急停无法停止直连。按 Ctrl+C 停止。", flush=True)
    if cfg.get("use_base", False):
        print("直连只跟随手臂，已启用的底盘始终接收三轴零速命令。", flush=True)

    period = 1.0 / rate
    try:
        with ExitStack() as stack:
            previous = signal.signal(signal.SIGTERM, _interrupt)
            stack.callback(signal.signal, signal.SIGTERM, previous)
            stack.enter_context(connected_robot(robot))
            _require_feedback(robot)
            if not robot.is_calibrated:
                raise RuntimeError("真机标定缺失或不匹配，请先检查标定。")
            stack.enter_context(connected_leader(leader, cfg))
            stack.callback(robot.stop_motion)
            while True:
                sampled_at = time.monotonic()
                action = mapping.map_action(leader.get_action())
                if time.monotonic() - sampled_at > timeout:
                    raise RuntimeError("主臂采样超时，停止直连遥操作。")
                if cfg.get("use_base", False):
                    action.update(BASE_STOP)
                robot.send_action(action, expires_at=sampled_at + timeout)
                time.sleep(max(0.0, period - (time.monotonic() - sampled_at)))
    except KeyboardInterrupt:
        print("已退出直连遥操作。", flush=True)


if __name__ == "__main__":
    main()
