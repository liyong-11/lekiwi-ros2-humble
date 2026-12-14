#!/usr/bin/env python3
"""比较主臂在关扭矩和零增益开扭矩时的机械阻力。"""

from contextlib import ExitStack

from hardware_tools import connected_bus, load_config, make_leader, preview_tool, tool_parser
from leader_setup import enable_passive_feedback


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, "leader"):
        return
    with ExitStack() as stack:
        bus = stack.enter_context(connected_bus(make_leader(cfg), disable_torque=True)).bus
        bus.disable_torque(num_retry=5)
        input("扭矩已关闭，请轻轻转动主臂关节后按回车...")
        stack.callback(enable_passive_feedback(bus, bus.motors))
        input("零增益扭矩已打开，请对比主臂关节阻力后按回车...")


if __name__ == "__main__":
    main()
