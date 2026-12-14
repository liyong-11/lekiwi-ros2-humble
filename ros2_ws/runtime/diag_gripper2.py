#!/usr/bin/env python3
"""最小复现：真机 arm_gripper（夹爪）到底能不能开合、读数是否冻结。

用法：
    conda activate lekiwi_act
    python diag_gripper2.py
"""

import time

from contextlib import ExitStack

from hardware_tools import connected_robot, load_config, make_robot, preview_tool, tool_parser
from leader_setup import enable_passive_feedback

def main():
    parser = tool_parser(__doc__)
    args = parser.parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, 'robot'):
        return
    with ExitStack() as stack:
        robot = make_robot(cfg)
        stack.enter_context(connected_robot(robot))

        print("arm_motors =", robot.arm_motors)
        print()

        # 1. 读夹爪当前原始状态
        print("=== 1. 当前状态 ===")
        for reg in ["Present_Position", "Present_Current", "P_Coefficient", "Goal_Position", "Torque_Enable"]:
            try:
                v = robot.bus.read(reg, "arm_gripper")
                print(f"  {reg:<20} = {v}")
            except Exception as e:
                print(f"  {reg:<20} 读取失败: {e}")

        stack.callback(enable_passive_feedback(robot.bus, ["arm_gripper"]))

        # 4. 读扭矩使能状态确认
        try:
            te = robot.bus.read("Torque_Enable", "arm_gripper")
            print(f"  Torque_Enable = {te} (1=开, 0=关)")
        except Exception as e:
            print(f"  读 Torque_Enable 失败: {e}")

        # 5. 尝试写 goal 让夹爪开合，观察读数
        print("\n=== 4. 尝试驱动夹爪开合 ===")
        for goal in [0.0, 50.0, 100.0]:
            try:
                robot.bus.write("Goal_Position", "arm_gripper", goal, normalize=True)
                print(f"  写 Goal_Position = {goal}（归一化）")
            except Exception as e:
                print(f"  写 goal={goal} 失败: {e}")
            time.sleep(1.0)
            try:
                p = robot.bus.sync_read("Present_Position", ["arm_gripper"])
                print(f"    → Present_Position = {p['arm_gripper']}")
            except Exception as e:
                print(f"    读位置失败: {e}")

        print()
        print("=== 结论 ===")
        print("如果 Present_Position 始终不变，说明夹爪读数冻结（扭矩未真正打开或舵机异常）。")
        print("如果写了 goal 后夹爪物理开合、读数也变，说明夹爪正常，问题在别处。")

        print("完成。")


if __name__ == "__main__":
    main()
