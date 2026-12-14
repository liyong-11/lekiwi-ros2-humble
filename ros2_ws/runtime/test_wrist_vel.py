#!/usr/bin/env python3
"""真机手腕速度模式接缝测试，主动转动手腕检查是否走短路。"""

import math
import time
from contextlib import ExitStack

from arm_mapping import finite_float, wrap180
from hardware_tools import connected_robot, load_config, make_robot, preview_tool, tool_parser

JOINT = "arm_wrist_roll"
TOLERANCE = 1.0


def main():
    parser = tool_parser(__doc__)
    args = parser.parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, "robot"):
        return
    if JOINT not in cfg.get("arm_velocity_joints", (JOINT,)):
        parser.error("请先在 runtime.json 中为 arm_wrist_roll 配置速度模式")

    robot = make_robot(cfg | {"use_base": False}, teleop=True, max_step=None)
    hz = finite_float(cfg.get("control_hz", 60))
    if hz <= 0:
        parser.error("control_hz 必须为正数")
    if not 0 < finite_float(cfg.get("arm_velocity_max_deg_s", 80)) <= 80:
        parser.error("手腕速度上限必须介于 0 和 80 度/秒之间")
    input("测试会主动转动手腕。确认手腕周围无障碍后按回车开始...")
    with ExitStack() as stack:
        stack.enter_context(connected_robot(robot))
        stack.callback(robot.stop_motion)
        if not robot.is_calibrated:
            raise RuntimeError("真机标定缺失或不匹配。")

        def present():
            return finite_float(robot.bus.sync_read("Present_Position", [JOINT])[JOINT])

        position = present()
        side = math.copysign(1, position)
        start = side * 169.0
        across = wrap180(start + side * 22.0)
        for label, target in (("接缝前起点", start), ("跨接缝", across), ("原路返回", start)):
            initial = present()
            required = wrap180(target - initial)
            direction = math.copysign(1, required)
            moved = 0.0
            current = initial
            deadline = time.monotonic() + 6.0
            while abs(wrap180(target - current)) >= TOLERANCE:
                if time.monotonic() >= deadline:
                    raise RuntimeError(f"{label} 未在时限内到达 {target:.1f}°")
                robot.send_action({f"{JOINT}.pos": target})
                time.sleep(1.0 / hz)
                previous = current
                current = present()
                moved += wrap180(current - previous)
                if direction * moved < -15.0:
                    raise RuntimeError(f"{label} 沿反方向移动 {abs(moved):.1f}°")
            print(f"{label}，实际移动 {moved:+.1f}°，最后读数 {current:.1f}°")
        robot.stop_motion()
        time.sleep(3.0)
        print(f"停止 3 秒后误差 {abs(wrap180(start - present())):.2f}°")


if __name__ == "__main__":
    main()
