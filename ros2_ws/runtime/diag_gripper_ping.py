#!/usr/bin/env python3
"""逐个读取真机舵机 ID 1–9 的位置、扭矩和锁状态。"""

from hardware_tools import load_config, preview_tool, tool_parser


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, "robot"):
        return

    import rustypot

    _, definition = rustypot.find_model("sts3215")
    bus = rustypot.Bus(cfg["robot_port"], 1_000_000, 0.1, dict.fromkeys(range(1, 10), definition))
    try:
        for motor_id in range(1, 10):
            try:
                position = bus.read_present_position(motor_id)
                torque = bus.read_torque_enable(motor_id)
                lock = bus.read_lock(motor_id)
                print(f"ID={motor_id} position={position} torque={torque} lock={lock}")
            except Exception as error:
                print(f"ID={motor_id} 无响应 ({error})")
    finally:
        bus.close()
    print("夹爪 ID 为 6，轮子 ID 为 7–9。")


if __name__ == "__main__":
    main()
