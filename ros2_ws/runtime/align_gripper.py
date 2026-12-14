#!/usr/bin/env python3
"""夹爪两点对齐：量出主臂夹爪"捏紧/张开"读数、真机夹爪"闭合/张开上限"读数，
算出 gripper 的比例和偏移，保存到 gripper_scale.json（给 teleop_direct.py --scale 用）。

真机保持默认增益（不改 P）。找张开上限时用小步递增，位置不再跟上就停，避免顶死。

用法：
    conda activate lekiwi_act
    python align_gripper.py
"""

import json
import time
from pathlib import Path

from contextlib import ExitStack

from hardware_tools import (
    config_path, connected_robot, load_config, make_leader, make_robot, preview_tool, tool_parser, write_json,
)
from leader_setup import connected_leader

def main():
    parser = tool_parser(__doc__)
    args = parser.parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, 'robot', 'leader'):
        return
    with ExitStack() as stack:
        robot = make_robot(cfg)
        stack.enter_context(connected_robot(robot))
        leader = make_leader(cfg)
        stack.enter_context(connected_leader(leader, cfg))

        def r_pos():
            return robot.bus.sync_read("Present_Position", ["arm_gripper"])["arm_gripper"]


        def r_load():
            for reg in ("Present_Load", "Present_Current"):
                try:
                    return robot.bus.read(reg, "arm_gripper")
                except Exception:
                    continue
            return None


        def l_pos():
            return leader.get_action()["gripper.pos"]


        def r_goal(v):
            robot.bus.write("Goal_Position", "arm_gripper", float(v), normalize=True)


        # ---------- 1. 主臂夹爪两端 ----------
        print("=" * 60)
        print("第 1 步：主臂夹爪两端")
        print("=" * 60)
        input(">>> 把【主臂夹爪完全捏紧】，按回车...")
        l_closed = l_pos()
        print(f"  主臂 捏紧 = {l_closed:.2f}")
        input(">>> 把【主臂夹爪完全张开】，按回车...")
        l_open = l_pos()
        print(f"  主臂 张开 = {l_open:.2f}")

        # ---------- 2. 真机夹爪两端 ----------
        print()
        print("=" * 60)
        print("第 2 步：真机夹爪两端（夹爪会先闭合，再一点点张开）")
        print("=" * 60)
        r_goal(0)
        time.sleep(2.0)
        r_closed = r_pos()
        print(f"  真机 goal=0 → 读数 {r_closed:.2f}   负载/电流 {r_load()}")

        samples = []
        stalled = 0
        r_open = r_closed
        goal = 0.0
        while goal < 100.0:
            goal = min(goal + 2.0, 100.0)
            r_goal(goal)
            time.sleep(0.5)
            p = r_pos()
            samples.append((goal, p))
            if int(goal) % 20 == 0 or goal == 100.0:
                print(f"  goal={goal:5.1f} → 读数 {p:.2f}")
            if p > r_open:
                r_open = p
            # 位置不再跟上 goal，认为到了上限
            if p < goal - 6:
                stalled += 1
                if stalled >= 2:
                    print(f"  位置不再跟上（goal={goal:.1f}, 读数 {p:.2f}），停止张开。")
                    break
            else:
                stalled = 0

        load_open = r_load()
        time.sleep(1.5)
        r_open = max(r_open, r_pos())
        print(f"  真机 张开上限读数 = {r_open:.2f}   此时负载/电流 {load_open}")

        # ---------- 3. 算比例和偏移 ----------
        print()
        print("=" * 60)
        print("第 3 步：映射")
        print("=" * 60)
        if abs(l_open - l_closed) < 1e-6 or abs(r_open - r_closed) < 1e-6:
            raise SystemExit("两端读数几乎相同，无法计算，请检查上面的数值。")

        k = (r_open - r_closed) / (l_open - l_closed)
        b = r_closed - k * l_closed
        print(f"  真机目标 = {k:.4f} × 主臂读数 + {b:.2f}")
        print(f"  例：主臂 25 → 真机 {k*25+b:.1f}，主臂 50 → 真机 {k*50+b:.1f}，主臂 {l_open:.1f} → 真机 {k*l_open+b:.1f}")

        # ---------- 4. 中间位置肉眼校验 ----------
        print()
        print("=" * 60)
        print("第 4 步：中间位置校验")
        print("=" * 60)
        input(">>> 把【主臂夹爪捏到大约一半开度】并保持住，按回车...")
        l_half = l_pos()
        g_half = k * l_half + b
        r_goal(g_half)
        time.sleep(1.5)
        print(f"  主臂 = {l_half:.2f} → 真机目标 {g_half:.1f}，真机实际 {r_pos():.2f}")
        ans = input(">>> 对比两边夹爪开口：真机比主臂 (1) 更大  (2) 更小  (3) 差不多  → 输入 1/2/3：")
        print(f"  你的回答：{ans}")

        # 收尾：松开，不要停在顶死位置
        r_goal(max(r_closed, min(r_open - 1.0, 30.0)))

        endpoints = Path(__file__).with_name("gripper_endpoints.json")
        scale_path = config_path(cfg, "teleop_scale_path", "gripper_scale.json")
        offset_path = config_path(cfg, "teleop_offset_path", "align_offset.json")
        scale = json.loads(scale_path.read_text()) if scale_path.is_file() else {}
        offsets = json.loads(offset_path.read_text()) if offset_path.is_file() else {}
        write_json(endpoints, {"l_closed": l_closed, "l_open": l_open, "r_closed": r_closed, "r_open": r_open})
        write_json(scale_path, scale | {"gripper": round(k, 4)})
        write_json(offset_path, offsets | {"gripper": round(b, 2)})
        print(f"夹爪比例和偏移分别保存在 {scale_path} 和 {offset_path}。")
        print("运行 match_gripper_mid.py 更新共享的夹爪映射。")
        print("完成。")


if __name__ == "__main__":
    main()
