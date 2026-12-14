"""对比手动转动主臂前后的原始位置、速度和目标。"""

from hardware_tools import connected_bus, load_config, make_leader, preview_tool, tool_parser


def snapshot(bus, label):
    print(label)
    for register in ("Present_Position", "Goal_Position", "Present_Speed", "Present_Load"):
        try:
            print(f"  {register}: {bus.sync_read(register, normalize=False)}")
        except (OSError, RuntimeError, ValueError) as error:
            print(f"  {register}: 读数失败 ({error})")


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, "leader"):
        return
    with connected_bus(make_leader(cfg), handshake=False) as leader:
        snapshot(leader.bus, "初始读数")
        input("请轻轻转动主臂肩关节后按回车...")
        snapshot(leader.bus, "转动后读数")


if __name__ == "__main__":
    main()
