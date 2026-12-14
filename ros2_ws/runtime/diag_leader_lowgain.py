#!/usr/bin/env python3
"""比较主臂在 P=0 和 P=2 时的阻力与位置反馈。"""

from contextlib import ExitStack

from hardware_tools import connected_bus, load_config, make_leader, preview_tool, tool_parser
from leader_setup import enable_passive_feedback


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, "leader"):
        return
    with connected_bus(make_leader(cfg)) as leader:
        bus = leader.bus
        for gain in (0, 2):
            with ExitStack() as setup:
                setup.callback(enable_passive_feedback(bus, bus.motors, p_gain=gain))
                print(f"P={gain}，初始位置", bus.sync_read("Present_Position", normalize=False))
                input("轻轻转动主臂后按回车...")
                print(f"P={gain}，转动后", bus.sync_read("Present_Position", normalize=False))


if __name__ == "__main__":
    main()
