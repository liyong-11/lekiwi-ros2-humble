#!/usr/bin/env python3
"""对比主臂在关扭矩和零增益开扭矩时的位置反馈。"""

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
        print("关扭矩，初始位置", bus.sync_read("Present_Position", normalize=False))
        input("轻轻转动主臂后按回车...")
        print("关扭矩，转动后", bus.sync_read("Present_Position", normalize=False))
        stack.callback(enable_passive_feedback(bus, bus.motors))
        print("零增益开扭矩，初始位置", bus.sync_read("Present_Position", normalize=False))
        input("轻轻转动主臂后按回车...")
        print("零增益开扭矩，转动后", bus.sync_read("Present_Position", normalize=False))


if __name__ == "__main__":
    main()
