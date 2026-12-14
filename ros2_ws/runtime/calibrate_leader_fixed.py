#!/usr/bin/env python3
"""用低增益和实时位置反馈标定 SO-101 主臂。"""

from contextlib import ExitStack
from dataclasses import asdict

from hardware_tools import connected_bus, load_config, make_leader, preview_tool, tool_parser, write_json
from leader_setup import enable_passive_feedback


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, "leader"):
        return

    from lerobot.motors import MotorCalibration

    with ExitStack() as stack:
        leader = stack.enter_context(connected_bus(make_leader(cfg), disable_torque=True))
        bus = leader.bus
        names = list(bus.motors)
        previous = bus.read_calibration()

        def restore_calibration():
            bus.disable_torque(num_retry=5)
            bus.write_calibration(previous, cache=False)

        with ExitStack() as rollback:
            rollback.callback(restore_calibration)
            bus.disable_torque(num_retry=5)
            bus.reset_calibration(names)
            stack.callback(enable_passive_feedback(bus, names))
            input("请把各主臂关节摆到行程中位，按回车记录零点...")
            midpoint = bus.sync_read("Present_Position", names, normalize=False)
            zero = (bus.resolution("sts3215") - 1) // 2
            homing = {name: max(-zero, min(zero, int(midpoint[name]) - zero)) for name in names}

            bus.disable_torque(num_retry=5)
            for name, offset in homing.items():
                bus.write("Homing_Offset", name, offset, normalize=False)
            bus.enable_torque()
            recorded = [name for name in names if name != "wrist_roll"]
            print(f"缓慢扫完整机械行程 {recorded}，扫完后按回车。")
            lower, upper = bus.record_ranges_of_motion(recorded)
            lower["wrist_roll"] = 0
            upper["wrist_roll"] = bus.resolution("sts3215") - 1
            calibration = {
                name: MotorCalibration(bus.motors[name].id, 0, homing[name], lower[name], upper[name])
                for name in names
            }
            bus.disable_torque(num_retry=5)
            bus.write_calibration(calibration)
            actual = bus.read_calibration()
            if actual != calibration:
                raise RuntimeError("写入后的主臂标定与测量结果不同。")
            path = leader.calibration_fpath
            path.parent.mkdir(parents=True, exist_ok=True)
            write_json(path, {name: asdict(value) for name, value in calibration.items()})
            rollback.pop_all()
    print(f"主臂标定保存到 {path}")


if __name__ == "__main__":
    main()
