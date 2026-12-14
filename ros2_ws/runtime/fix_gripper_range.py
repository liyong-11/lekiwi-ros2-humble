#!/usr/bin/env python3
"""测量并修复真机夹爪的活动范围，变更前需确认两端。"""

import json
import shutil
import time
from contextlib import ExitStack
from datetime import datetime

from hardware_tools import config_path, connected_robot, load_config, make_robot, preview_tool, tool_parser, write_json

MOTOR = "arm_gripper"
PROBE_MIN, PROBE_MAX = 1024, 3800
STEP = 16
STALL = 12
MIN_REGISTER, MAX_REGISTER = "Min_Position_Limit", "Max_Position_Limit"


def probe(bus, direction):
    """Move in small increments until the position stops tracking the goal."""
    goal = bus.read("Present_Position", MOTOR, normalize=False)
    extreme = goal
    stall = 0
    next_goal = goal + direction * STEP
    while PROBE_MIN <= next_goal <= PROBE_MAX:
        goal = next_goal
        bus.write("Goal_Position", MOTOR, goal, normalize=False)
        time.sleep(0.4)
        position = bus.read("Present_Position", MOTOR, normalize=False)
        if direction * (position - extreme) > 0:
            extreme = position
        stall = stall + 1 if direction * (goal - position) > STALL else 0
        if stall == 2:
            break
        next_goal += direction * STEP
    return extreme


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, "robot"):
        return

    robot = make_robot(cfg)
    path = robot.calibration_fpath
    file_calibration = json.loads(path.read_text(encoding="utf-8"))
    open_range = file_calibration[MOTOR]
    previous_file_limits = (open_range["range_min"], open_range["range_max"])
    input("夹爪会主动运动。确认手和异物已离开夹爪后按回车开始...")
    with connected_robot(robot):
        bus = robot.bus

        def limits():
            return tuple(bus.read(reg, MOTOR, normalize=False) for reg in (MIN_REGISTER, MAX_REGISTER))

        def set_limits(values, *, enable=False):
            bus.disable_torque([MOTOR], num_retry=5)
            present = bus.read("Present_Position", MOTOR, normalize=False)
            for register, value in zip((MIN_REGISTER, MAX_REGISTER), values):
                bus.write(register, MOTOR, value, normalize=False)
            if limits() != values:
                raise RuntimeError("无法确认夹爪限位写入成功")
            if enable:
                goal = max(values[0], min(values[1], present))
                bus.write("Goal_Position", MOTOR, goal, normalize=False)
                bus.enable_torque([MOTOR])

        previous_eeprom_limits = limits()
        with ExitStack() as rollback:
            rollback.callback(set_limits, previous_eeprom_limits)
            set_limits((PROBE_MIN, PROBE_MAX), enable=True)
            low = probe(bus, -1)
            closed = input(f"夹爪停在 {low}，确认两指已合拢？(y/n) ").strip().lower() == "y"
            high = probe(bus, 1)
            opened = input(f"夹爪停在 {high}，确认已完全张开？(y/n) ").strip().lower() == "y"
            lo, hi = previous_file_limits
            updated = (
                low + 8 if closed and low < lo - 40 else lo,
                high - 8 if opened and high < hi - 40 else hi,
            )
            if updated == previous_file_limits:
                print("测量完成，恢复原来的夹爪限位。")
                return
            if not 0 <= updated[0] < updated[1] <= 4095:
                raise ValueError(f"无效的夹爪范围 {updated}")
            if input(f"将标定范围从 {previous_file_limits} 写为 {updated}？(y/n) ").strip().lower() != "y":
                return

            set_limits(updated)
            stamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
            shutil.copy2(path, path.with_name(f"{path.name}.bak-{stamp}"))
            open_range["range_min"], open_range["range_max"] = updated
            for key, filename in (
                ("teleop_gripper_map_path", "gripper_map.json"), ("teleop_scale_path", "gripper_scale.json")
            ):
                mapping = config_path(cfg, key, filename)
                if mapping.is_file():
                    backup = mapping.with_name(f"{mapping.name}.bak-{stamp}")
                    mapping.rename(backup)
                    rollback.callback(backup.rename, mapping)
            write_json(path, file_calibration)
            rollback.pop_all()
    print("夹爪标定写入完成。请重新运行 align_gripper.py 和 match_gripper_mid.py 更新夹爪映射。")


if __name__ == "__main__":
    main()
