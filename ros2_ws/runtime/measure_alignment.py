#!/usr/bin/env python3
"""测量主臂和真机相同姿势时的零位偏移。"""

from contextlib import ExitStack

from arm_mapping import LEADER_JOINTS, finite_float, wrap180
from hardware_tools import connected_bus, load_config, make_leader, make_robot, preview_tool, tool_parser
from leader_setup import connected_leader, enable_passive_feedback


def measure_alignment(cfg):
    with ExitStack() as stack:
        leader = stack.enter_context(connected_leader(make_leader(cfg), cfg))
        robot = stack.enter_context(connected_bus(make_robot(cfg)))
        if not robot.is_calibrated:
            raise ValueError("真机标定缺失或不匹配。")
        stack.callback(enable_passive_feedback(robot.bus, robot.arm_motors))
        input("请支撑两台机械臂，摆成相同姿势后按回车读取角度...")
        leader_action = leader.get_action()
        robot_present = robot.bus.sync_read("Present_Position", robot.arm_motors)

        offsets = {}
        print(f"{'关节':<16} {'主臂':>10} {'真机':>10} {'偏移':>10}")
        for joint in LEADER_JOINTS:
            leader_value = finite_float(leader_action[f"{joint}.pos"])
            robot_value = finite_float(robot_present[f"arm_{joint}"])
            offset = robot_value - leader_value
            if joint == "wrist_roll":
                offset = wrap180(offset)
            offsets[joint] = round(offset, 2)
            print(f"{joint:<16} {leader_value:>10.1f} {robot_value:>10.1f} {offset:>10.2f}")
        return offsets


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if not preview_tool(args, cfg, "leader", "robot"):
        measure_alignment(cfg)


if __name__ == "__main__":
    main()
