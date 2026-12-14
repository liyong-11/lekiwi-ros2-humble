#!/usr/bin/env python3
"""暂时释放真机手臂阻力，允许手动摆姿势并读取关节位置。"""

from contextlib import ExitStack

from hardware_tools import connected_bus, load_config, make_robot, preview_tool, tool_parser
from leader_setup import enable_passive_feedback


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, "robot"):
        return
    with ExitStack() as stack:
        robot = stack.enter_context(connected_bus(make_robot(cfg)))
        stack.callback(enable_passive_feedback(robot.bus, robot.arm_motors))
        positions = robot.bus.sync_read("Present_Position", robot.arm_motors)
        for name, value in positions.items():
            print(f"{name:<20} {value:>8.1f}")
        input("真机手臂处于低增益。支撑手臂并完成手动调整后，按回车结束。")


if __name__ == "__main__":
    main()
