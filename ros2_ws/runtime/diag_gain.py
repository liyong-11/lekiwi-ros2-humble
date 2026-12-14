#!/usr/bin/env python3
"""诊断主臂 P/I/D 能否在关闭扭矩时写入、读取并恢复。"""

from contextlib import ExitStack

from hardware_tools import connected_bus, load_config, make_leader, preview_tool, tool_parser
from leader_setup import GAIN_REGISTERS, enable_passive_feedback


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, "leader"):
        return
    with ExitStack() as stack:
        bus = stack.enter_context(connected_bus(make_leader(cfg))).bus
        stack.callback(enable_passive_feedback(bus, bus.motors))
        for name in bus.motors:
            gains = [bus.read(register, name, normalize=False) for register in GAIN_REGISTERS]
            print(f"{name:16s} P={gains[0]} I={gains[1]} D={gains[2]}")
    print("原始增益已恢复，主臂扭矩已关闭。")


if __name__ == "__main__":
    main()
