#!/usr/bin/env python3
"""读出配置的两个串口上的舵机 ID，核对主臂和真机的接线。"""

from hardware_tools import load_config, preview_tool, tool_parser


def probe(role, port):
    import rustypot

    _, definition = rustypot.find_model("sts3215")
    bus = rustypot.Bus(port, 1_000_000, 0.1, dict.fromkeys(range(1, 13), definition))
    detected = []
    try:
        for motor_id in range(1, 13):
            try:
                model = bus.read_register(motor_id, "model_number")
                position = bus.read_present_position(motor_id)
            except Exception:
                continue
            detected.append(motor_id)
            print(f"ID={motor_id:2d} model={model} position={position}")
    finally:
        bus.close()
    expected = list(range(1, 7 if role == "leader" else 10))
    print(f"{role} @ {port}: 预期 {expected}，读到 {detected}")


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, "robot", "leader"):
        return
    for role in ("robot", "leader"):
        probe(role, cfg[f"{role}_port"])


if __name__ == "__main__":
    main()
