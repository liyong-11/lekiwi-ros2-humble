#!/usr/bin/env python3
"""真机手腕滚转"速度模式"测试：不动硬件，看能不能让真机整圈跟随主臂。

原理：位置模式下真机跨接缝（+180/-180）会绕远路。速度模式没有目标位置，只有转速，
所以不存在接缝问题。用软件按圆周算出"离目标还差多少度"，据此给转速，真机就永远沿短路转。

过程：把真机手腕滚转换到速度模式，闭环控制它：
    1) 挪到离接缝约 11 度的位置
    2) 跨过接缝（应该只转约 22 度）
    3) 原路转回来
    4) 停住保持 3 秒，看会不会漂移
结束后切回位置模式。真机其他关节不动，主臂不动。

注意：这台真机的速度模式之前没用过（底盘轮子没启用过），结果以本次测试为准。

用法：
    conda activate lekiwi_act
    python test_wrist_vel.py
"""

import json
import time
from pathlib import Path

from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

JOINT = "arm_wrist_roll"
KP = 5.0            # 转速 = KP × 角度差（每秒），差 10 度时 50 度/秒
VMAX = 80.0         # 最高转速（度/秒）
TOL = 1.0           # 离目标多近算到位（度）
START = 169.0       # 起点到接缝的距离（度），接缝在 +180 或 -180
CROSS = 22.0        # 跨接缝转过的角度
ABORT_DEG = 15.0    # 反方向转超过多少度判定绕远路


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
    bus = robot.bus

    def present():
        return float(bus.sync_read("Present_Position", [JOINT])[JOINT])

    def set_speed(degps):
        bus.sync_write("Goal_Velocity", {JOINT: LeKiwi._degps_to_raw(float(degps))})

    def servo_to(target, max_time, expect_dir):
        """速度模式闭环走向 target。返回 (状态, 实际转过的角度, 最终读数)。"""
        t0 = time.perf_counter()
        cum = 0.0
        p_prev = present()
        settle = 0
        status = "timeout"
        while time.perf_counter() - t0 < max_time:
            p = present()
            cum += wrap180(p - p_prev)
            p_prev = p
            err = wrap180(target - p)
            if expect_dir and cum * expect_dir < -ABORT_DEG:
                status = "wrong_way"
                break
            settle = settle + 1 if abs(err) < TOL else 0
            if settle >= 8:
                status = "ok"
                break
            v = max(-VMAX, min(VMAX, KP * err))
            set_speed(v)
            time.sleep(1.0 / 30.0)
        set_speed(0.0)
        return status, cum, present()

    def restore_position_mode():
        try:
            set_speed(0.0)
            bus.disable_torque([JOINT])
            bus.set_operating_mode("position", JOINT)
            bus.enable_torque([JOINT])
        except Exception as e:
            print(f"  [warning] 切回位置模式失败：{e}")

    try:
        p0 = present()
        side = 1 if p0 >= 0 else -1      # 读数为正就从 +180 跨到 -180，否则反过来
        seam = 180 if side > 0 else -180
        start = side * START
        beyond = wrap180(start + side * CROSS)

        print("=" * 60)
        print(f"真机手腕滚转当前读数 {p0:.1f}°，接缝在 {seam}° 那一侧")
        print(f"测试会先挪到 {start:.1f}°，跨过接缝到 {beyond:.1f}°（应该只转约 {CROSS:.0f}°），再转回来。")
        print("请让手和异物离开真机手腕和夹爪。真机其他关节不动。")
        print("=" * 60)
        input(">>> 按回车开始（此时关掉窗口或 Ctrl+C，真机不会动）...")

        # 切到速度模式（切模式时必须先关扭矩）
        bus.disable_torque([JOINT])
        bus.set_operating_mode("velocity", JOINT)
        bus.enable_torque([JOINT])
        set_speed(0.0)
        print("\n已切到速度模式。", flush=True)
        time.sleep(0.3)

        status = "ok"

        def step(title, target, max_time):
            nonlocal status
            d0 = wrap180(target - present())
            direction = 1 if d0 > 0 else -1
            print(f"\n{title}：目标 {target:.1f}°（要转 {d0:+.1f}°）")
            t0 = time.perf_counter()
            st, cum, p_end = servo_to(target, max_time, direction if abs(d0) > 2 * TOL else 0)
            print(f"  {st}：实际转了 {cum:+.1f}°，最后读数 {p_end:.1f}°，用时 {time.perf_counter() - t0:.1f} 秒", flush=True)
            if st != "ok":
                status = st
            return st

        if step("第 1 步：挪到起点", start, 6.0) == "ok":
            if step("第 2 步：跨过接缝", beyond, 6.0) == "ok":
                if step("第 3 步：原路转回", start, 6.0) == "ok":
                    # 第 4 步：保持 3 秒，看漂移
                    print("\n第 4 步：停在原地保持 3 秒")
                    t0 = time.perf_counter()
                    worst = 0.0
                    while time.perf_counter() - t0 < 3.0:
                        err = wrap180(start - present())
                        worst = max(worst, abs(err))
                        set_speed(max(-VMAX, min(VMAX, KP * err)))
                        time.sleep(1.0 / 30.0)
                    set_speed(0.0)
                    print(f"  保持期间离目标最远 {worst:.2f}°，最后差 {abs(wrap180(start - present())):.2f}°")

        print()
        print("=" * 60)
        print("结果")
        print("=" * 60)
        if status == "ok":
            print("  ✅ 速度模式下真机跨接缝走的是短路，也能停住保持：可以用速度模式做整圈跟随")
        elif status == "wrong_way":
            print("  ❌ 速度模式下真机也走反了：这条路不通")
        else:
            print("  ⚠️ 真机没能到达目标（不动、太慢或停不准）：请把上面的输出贴回来")
    finally:
        restore_position_mode()
        try:
            robot.disconnect()
        except Exception:
            pass
        print("已切回位置模式。完成。")


if __name__ == "__main__":
    main()
