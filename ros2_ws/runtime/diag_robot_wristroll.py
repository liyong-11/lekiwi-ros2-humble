#!/usr/bin/env python3
"""诊断真机 wrist_roll（手腕滚转）为什么锁住/转不动。

用法：
    conda activate lekiwi_act
    python diag_robot_wristroll.py
"""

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

        # 读当前状态
        present = robot.bus.sync_read("Present_Position", robot.arm_motors)
        print("当前角度：")
        for k, v in present.items():
            print(f"  {k:<20} {v:>8.1f}°")

        print()
        print("=== 测试 wrist_roll 能否被 P=0 松开 ===")

        # 1. 读 wrist_roll 的 P 系数当前值
        try:
            p = robot.bus.read("P_Coefficient", "arm_wrist_roll")
            print(f"arm_wrist_roll P_Coefficient = {p}")
        except Exception as e:
            print(f"读 P_Coefficient 失败: {e}")

        stack.callback(enable_passive_feedback(robot.bus, ["arm_wrist_roll"]))

        print()
        print(">>> 现在请用手拧真机的手腕（夹爪根部那段），感受松紧 <<<")
        print(">>> 同时观察下方角度是否变化 <<<")

        import time
        last = None
        for _ in range(30):  # 30 秒
            p = robot.bus.sync_read("Present_Position", ["arm_wrist_roll"])
            v = p["arm_wrist_roll"]
            if v != last:
                print(f"  arm_wrist_roll 角度变化: {last} -> {v}")
                last = v
            time.sleep(1)

        print("完成。")


if __name__ == "__main__":
    main()
