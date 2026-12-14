#!/usr/bin/env python3
"""在相同物理姿势下测量并保存主臂到真机的零位偏移。"""

from hardware_tools import config_path, load_config, preview_tool, tool_parser, write_json
from measure_alignment import measure_alignment


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, "leader", "robot"):
        return
    output = config_path(cfg, "teleop_offset_path", "align_offset.json")
    offsets = measure_alignment(cfg)
    write_json(output, offsets)
    print(f"偏移已保存到 {output}。请在 runtime.json 中使用该映射路径。")


if __name__ == "__main__":
    main()
