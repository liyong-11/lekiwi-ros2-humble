#!/usr/bin/env python3
"""真机手腕滚转"接缝"测试：确认真机手腕跨过 +180/-180 时走的是短路还是绕远路。

背景：手腕滚转是整圈关节，角度读数在 -180/+180 处跳变，这个跳变点叫"接缝"。
现在遥操作里"主臂角度 + 偏移"超出 ±180 后真机就顶住不动，两边因此转不到一起。
要让真机整圈跟随，必须先确认它跨接缝时走的是短路（约 22 度）。

过程：真机手腕先挪到离接缝约 11 度的位置，然后每步 2 度跨过接缝，再走约 11 度。
真机一旦走反方向，脚本会立即把它退回接缝前的位置并停止。
真机其他关节不动。

用法：
    conda activate lekiwi_act
    python test_wrist_wrap.py
"""

import json
import math
import time
from pathlib import Path

from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

JOINT = "arm_wrist_roll"
STEP = 2.0          # 每步转动的度数
START = 169.0       # 起点到接缝的距离（度），接缝在 +180 或 -180
NEAR = 1.5          # 读数离目标多近算到位
TIMEOUT = 1.0       # 单步最多等多久（秒）
WRONG_WAY = 4.0     # 反方向偏离这一步起点多少度，判定为绕远路


def wrap180(a):
    """把角度折算到 [-180, 180)。"""
    return (a + 180.0) % 360.0 - 180.0


def main():
    cfg_path = Path(__file__).resolve().parent.parent / "config" / "runtime.json"
    cfg = json.loads(cfg_path.read_text())

    robot = LeKiwi(LeKiwiConfig(
        port=cfg["robot_port"],
        id=cfg["robot_id"],
        use_degrees=True,
        use_base=False,
    ))
    robot.connect(calibrate=False)

    def present():
        return float(robot.bus.sync_read("Present_Position", [JOINT])[JOINT])

    def send_goal(v):
        robot.bus.write("Goal_Position", JOINT, float(v), normalize=True)

    def move_to(target, direction):
        """让手腕走向 target 并等待到位。返回 (状态, 读数, 耗时秒)。

        direction 是期望的运动方向（+1 读数增大 / -1 读数减小）。中途发现读数反向移动超过
        WRONG_WAY 度就返回 wrong_way；超时未到位返回 timeout。
        """
        t0 = time.perf_counter()
        p_start = present()
        send_goal(target)
        p = p_start
        while time.perf_counter() - t0 < TIMEOUT:
            p = present()
            if -wrap180(p - p_start) * direction > WRONG_WAY:
                return "wrong_way", p, time.perf_counter() - t0
            if abs(wrap180(p - target)) < NEAR:
                return "ok", p, time.perf_counter() - t0
            time.sleep(0.02)
        return "timeout", p, time.perf_counter() - t0

    try:
        p0 = present()
        side = 1 if p0 >= 0 else -1      # 读数为正就从 +180 跨到 -180，否则反过来
        seam = 180 if side > 0 else -180
        start = side * START

        print("=" * 60)
        print(f"真机手腕滚转当前读数 {p0:.1f}°，接缝在 {seam}° 那一侧")
        print(f"测试会先挪到 {start:.1f}°，再每步 {STEP:.0f}° 跨过接缝，最后到 {wrap180(start + side * STEP * 10):.1f}°")
        print("请让手和异物离开真机手腕和夹爪。真机其他关节不动。")
        print("=" * 60)
        input(">>> 按回车开始（此时关掉窗口或 Ctrl+C，真机不会动）...")

        turned = 0.0
        prev = p0
        status = "ok"
        end = p0

        def run(targets, direction):
            """依次走向 targets，记录每一步。到位返回 True，否则 False。"""
            nonlocal turned, prev, status, end
            for tgt in targets:
                st, p, dt = move_to(tgt, direction)
                print(f"  目标 {tgt:7.1f}°  →  读数 {p:7.1f}°   {st}  ({dt * 1000:.0f} ms)", flush=True)
                if st != "ok":
                    status = st
                    return False
                turned += wrap180(p - prev)
                prev = p
                end = p
            return True

        # 1) 先在同一侧挪到起点（不跨接缝）
        print(f"\n第 1 步：挪到起点 {start:.1f}°")
        dist = wrap180(start - p0)
        n = max(1, math.ceil(abs(dist) / STEP))
        approach = [wrap180(p0 + dist * (i + 1) / n) for i in range(n)]
        if run(approach, 1 if dist > 0 else -1):
            # 2) 每步 2° 跨过接缝
            print(f"\n第 2 步：跨接缝（接缝在 {seam}°）")
            crossing = [wrap180(start + side * STEP * k) for k in range(1, 11)]
            run(crossing, side)

        # 3) 收尾：正常结束停在最后位置；出错则退回最后一次到位的位置
        if status != "ok":
            send_goal(prev)
            time.sleep(0.6)
        send_goal(present())

        print()
        print("=" * 60)
        print("结果")
        print("=" * 60)
        print(f"  从 {p0:.1f}° 出发，手腕实际转了 {turned:+.1f}°，最后在 {present():.1f}°")
        if status == "ok":
            print("  ✅ 真机跨接缝走的是短路：可以按整圈方式跟随（teleop_direct.py --wrap-joints wrist_roll）")
        elif status == "wrong_way":
            print("  ❌ 真机跨接缝时绕了远路：不能用整圈跟随，只能重装真机手腕舵机盘")
        else:
            print("  ⚠️ 真机在半路停住不动：请把上面的输出贴回来")
    finally:
        try:
            robot.disconnect()
        except Exception:
            pass
        print("完成。")


if __name__ == "__main__":
    main()
