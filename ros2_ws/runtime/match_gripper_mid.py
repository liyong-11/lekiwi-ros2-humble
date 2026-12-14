#!/usr/bin/env python3
"""夹爪中间位置量化校验：主臂捏到约一半并保持，真机夹爪试几个开度，由你选出和主臂一致的那个。

默认保留两端映射。当中间点与线性估计相差超过 3 时保存三点折线。

真机保持默认增益（不改 P）。

用法：
    conda activate lekiwi_act
    python match_gripper_mid.py
    # 两端读数如需更新：
    # python match_gripper_mid.py --l-closed 0.24 --l-open 96.68 --r-closed 0.33 --r-open 82.59
"""

import json
import time
from pathlib import Path

from contextlib import ExitStack

from arm_mapping import finite_float
from hardware_tools import (
    config_path, connected_robot, load_config, make_leader, make_robot, preview_tool, tool_parser, write_json,
)
from leader_setup import connected_leader

def main():
    parser = tool_parser(__doc__)
    parser.add_argument("--l-closed", type=float, default=None, help="默认读 align_gripper.py 存下的 gripper_endpoints.json")
    parser.add_argument("--l-open", type=float, default=None)
    parser.add_argument("--r-closed", type=float, default=None)
    parser.add_argument("--r-open", type=float, default=None)
    args = parser.parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, 'robot', 'leader'):
        return
    # 没手动给的两端读数，从 align_gripper.py 的存档里读
    if any(getattr(args, k) is None for k in ("l_closed", "l_open", "r_closed", "r_open")):
        ep_path = Path(__file__).parent / "gripper_endpoints.json"
        if not ep_path.exists():
            parser.error("没有给出两端读数，也找不到 gripper_endpoints.json，请先运行 align_gripper.py")
        ep = json.loads(ep_path.read_text())
        for k in ("l_closed", "l_open", "r_closed", "r_open"):
            if getattr(args, k) is None:
                setattr(args, k, ep[k])
    for name in ("l_closed", "l_open", "r_closed", "r_open"):
        value = finite_float(getattr(args, name))
        if not 0 <= value <= 100:
            parser.error(f"{name} 必须介于 0 与 100 之间")
    if args.l_closed == args.l_open or args.r_closed >= args.r_open:
        parser.error("夹爪两端读数无有效开度范围")
    with ExitStack() as stack:
        robot = make_robot(cfg)
        stack.enter_context(connected_robot(robot))
        leader = make_leader(cfg)
        stack.enter_context(connected_leader(leader, cfg))

        def l_pos():
            return leader.get_action()["gripper.pos"]


        def r_goal(v):
            v = max(args.r_closed, min(args.r_open, float(v)))
            robot.bus.write("Goal_Position", "arm_gripper", v, normalize=True)
            time.sleep(1.2)
            return robot.bus.sync_read("Present_Position", ["arm_gripper"])["arm_gripper"]


        k = (args.r_open - args.r_closed) / (args.l_open - args.l_closed)
        b = args.r_closed - k * args.l_closed

        print("=" * 60)
        print("把【主臂夹爪捏到大约一半开度】，整个过程中尽量保持不动。")
        print("=" * 60)
        input(">>> 摆好后按回车开始...")
        l0 = l_pos()
        print(f"  主臂读数 = {l0:.2f}")

        g = k * l0 + b
        step = 8.0
        l_readings = []
        matched = False
        for i in range(8):
            actual = r_goal(g)
            l_now = l_pos()
            l_readings.append(l_now)
            print(f"\n  第 {i+1} 轮：主臂 = {l_now:.2f}   真机夹爪目标 = {g:.1f}（实际 {actual:.2f}）")
            ans = input("  对比两边夹爪开口：真机 (1) 更大  (2) 更小  (3) 差不多  → 输入 1/2/3：").strip()
            if ans == "3":
                matched = True
                break
            if ans == "1":
                g -= step
            elif ans == "2":
                g += step
            else:
                print("  输入无效，这一轮不作调整。")
                l_readings.pop()
                continue
            step = max(step / 2.0, 1.0)

        if not matched:
            raise SystemExit("未确认中间点，保留现有夹爪映射。")
        l_mid = sum(l_readings) / len(l_readings)
        drift = max(l_readings) - min(l_readings)
        g_linear = k * l_mid + b

        print()
        print("=" * 60)
        print("结果")
        print("=" * 60)
        print(f"  主臂中间点 = {l_mid:.2f}（过程中浮动 {drift:.2f}）")
        print(f"  选出的真机开度 = {g:.1f}")
        print(f"  线性映射给的值 = {g_linear:.1f}   相差 {g - g_linear:+.1f}")

        if drift > 4.0 or not min(args.l_closed, args.l_open) < l_mid < max(args.l_closed, args.l_open):
            raise SystemExit("主臂中间点不可靠，保留现有夹爪映射。")
        g = max(args.r_closed, min(args.r_open, g))
        points = [[args.l_closed, args.r_closed], [args.l_open, args.r_open]]
        if abs(g - g_linear) > 3.0:
            points.append([l_mid, g])
        # Return the gripper to the last safe linear target before committing calibration.
        r_goal(g_linear)
        out = config_path(cfg, "teleop_gripper_map_path", "gripper_map.json")
        write_json(out, {"points": sorted(points)})
        print(f"夹爪映射已保存到 {out}。")
        print("完成。")


if __name__ == "__main__":
    main()
