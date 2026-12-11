#!/usr/bin/env python3
"""夹爪中间位置量化校验：主臂捏到约一半并保持，真机夹爪试几个开度，由你选出和主臂一致的那个。

如果选出的值和线性映射（align_gripper.py 算的）相差超过 3，说明线性映射不够，
保存三点折线到 gripper_map.json（teleop_direct.py --gripper-map 用）；
否则删除 gripper_map.json，继续用线性映射（--scale）即可。

真机保持默认增益（不改 P）。

用法：
    conda activate lekiwi_act
    python match_gripper_mid.py
    # 两端读数如需更新：
    # python match_gripper_mid.py --l-closed 0.24 --l-open 96.68 --r-closed 0.33 --r-open 82.59
"""

import argparse
import json
import time
from pathlib import Path

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

parser = argparse.ArgumentParser(description=__doc__)
parser.add_argument("--l-closed", type=float, default=None, help="默认读 align_gripper.py 存下的 gripper_endpoints.json")
parser.add_argument("--l-open", type=float, default=None)
parser.add_argument("--r-closed", type=float, default=None)
parser.add_argument("--r-open", type=float, default=None)
args = parser.parse_args()

# 没手动给的两端读数，从 align_gripper.py 的存档里读
if any(getattr(args, k) is None for k in ("l_closed", "l_open", "r_closed", "r_open")):
    ep_path = Path(__file__).parent / "gripper_endpoints.json"
    if not ep_path.exists():
        parser.error("没有给出两端读数，也找不到 gripper_endpoints.json，请先运行 align_gripper.py")
    ep = json.loads(ep_path.read_text())
    for k in ("l_closed", "l_open", "r_closed", "r_open"):
        if getattr(args, k) is None:
            setattr(args, k, ep[k])

robot = LeKiwi(LeKiwiConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='lekiwi', use_degrees=True, use_base=False,
))
robot.connect(calibrate=False)

leader = SO101Leader(SO101LeaderConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C94082806-if00',
    id='so101_leader1', use_degrees=True,
))
leader.connect(calibrate=False)

# 只有主臂需要 P=0 + 开扭矩（否则主臂读数冻结）
for n in ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']:
    leader.bus.write('P_Coefficient', n, 0, normalize=False)
    leader.bus.write('I_Coefficient', n, 0, normalize=False)
    leader.bus.write('D_Coefficient', n, 0, normalize=False)
leader.bus.enable_torque()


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

out = Path(__file__).parent / "gripper_map.json"
if drift > 4.0:
    print("  ⚠️ 主臂在过程中浮动超过 4，结果不可靠，请重新运行并尽量保持主臂不动。")
    print("  未保存任何文件。")
elif abs(g - g_linear) > 3.0:
    if not matched:
        print("  ⚠️ 8 轮内没有选到“差不多”，按最后一次的值保存，建议重新运行确认。")
    points = [
        [args.l_closed, args.r_closed],
        [round(l_mid, 2), round(g, 2)],
        [args.l_open, args.r_open],
    ]
    out.write_text(json.dumps({"points": points}, indent=4))
    print(f"  ✅ 线性映射不够，已保存三点折线到: {out}")
    print("     启动遥操作时加：--gripper-map gripper_map.json")
else:
    if out.exists():
        out.unlink()
    print(f"  ✅ 和线性映射基本一致（{'已选到“差不多”' if matched else '未选到“差不多”，按线性处理'}），不需要折线。")
    print("     启动遥操作时用：--scale gripper_scale.json")

# 收尾
r_goal(k * l_mid + b)
try:
    robot.disconnect()
except Exception:
    pass
try:
    leader.disconnect()
except Exception:
    pass
print("完成。")
