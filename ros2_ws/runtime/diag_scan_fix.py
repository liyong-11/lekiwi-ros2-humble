#!/usr/bin/env python3
"""验证零增益主臂的位置会随手动扫描实时更新。"""

import time
from contextlib import ExitStack

from hardware_tools import connected_bus, load_config, make_leader, preview_tool, tool_parser
from leader_setup import enable_passive_feedback


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, "leader"):
        return
    with ExitStack() as stack:
        bus = stack.enter_context(connected_bus(make_leader(cfg))).bus
        stack.callback(enable_passive_feedback(bus, bus.motors))
        before = bus.sync_read("Present_Position", normalize=False)
        print("请在接下来的 5 秒内轻轻扫动主臂，避免碰到机械限位。")
        time.sleep(5)
        after = bus.sync_read("Present_Position", normalize=False)
        for name, position in before.items():
            print(f"{name:16s} 原始位置 {position} → {after[name]}")


if __name__ == "__main__":
    main()
