#!/usr/bin/env python3
"""诊断主臂和真机的夹爪（gripper）开合是否一致、方向是否反了。

用法：
    conda activate lekiwi_act
    python diag_gripper.py
"""

from contextlib import ExitStack

from hardware_tools import connected_robot, load_config, make_leader, make_robot, preview_tool, tool_parser
from leader_setup import connected_leader, enable_passive_feedback


def main():
    args = tool_parser(__doc__).parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, 'robot', 'leader'):
        return
    with ExitStack() as stack:
        robot = make_robot(cfg)
        stack.enter_context(connected_robot(robot))
        leader = make_leader(cfg)
        stack.enter_context(connected_leader(leader, cfg))

        stack.callback(enable_passive_feedback(robot.bus, ["arm_gripper"]))

        def read_grippers(tag):
            la = leader.get_action()
            rp = robot.bus.sync_read("Present_Position", robot.arm_motors)
            lv = la["gripper.pos"]
            rv = rp["arm_gripper"]
            print(f"[{tag}] 主臂 gripper={lv:8.2f}%   真机 arm_gripper={rv:8.2f}%   差={rv-lv:8.2f}")
            return lv, rv


        print("=" * 60)
        print("夹爪开合诊断。请按提示操作主臂夹爪：")
        print("=" * 60)

        input("\n>>> 1) 现在把【主臂夹爪完全捏合（夹紧）】，然后按回车...")
        l_closed, r_closed = read_grippers("夹紧")

        input("\n>>> 2) 现在把【主臂夹爪完全张开】，然后按回车...")
        l_open, r_open = read_grippers("张开")

        print()
        print("=" * 60)
        print("分析：")
        print(f"  主臂：夹紧={l_closed:.1f}%  张开={l_open:.1f}%  → {'夹紧角度更大' if l_closed > l_open else '张开角度更大'}")
        print(f"  真机：夹紧={r_closed:.1f}%  张开={r_open:.1f}%  → {'夹紧角度更大' if r_closed > r_open else '张开角度更大'}")

        # 判断方向是否反了
        leader_dir = "夹紧>张开" if l_closed > l_open else "张开>夹紧"
        robot_dir = "夹紧>张开" if r_closed > r_open else "张开>夹紧"
        if leader_dir == robot_dir:
            print(f"  → 方向一致（都 {leader_dir}），SIGN 应为 +1")
        else:
            print(f"  → ⚠️ 方向相反！主臂{leader_dir}，真机{robot_dir}，SIGN 应为 -1")
            print("     需在 配置里的夹爪映射中录入实际开合方向")

        print()
        print("注意：主臂夹爪和真机夹爪的机械结构不同，'角度'不是同一物理含义。")
        print("如果两边开合方向一致，但物理开口不一致，那是机械差异，")
        print("可考虑给 gripper 加一个固定偏移，或接受这个差异。")

        print("完成。")


if __name__ == "__main__":
    main()
