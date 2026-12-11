#!/usr/bin/env python3
"""诊断真机 wrist_roll（手腕滚转）为什么锁住/转不动。

用法：
    conda activate lekiwi_act
    python diag_robot_wristroll.py
"""

from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

robot = LeKiwi(LeKiwiConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='lekiwi', use_degrees=True, use_base=False,
))
robot.connect(calibrate=False)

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

# 2. 设 P=0
try:
    robot.bus.write("P_Coefficient", "arm_wrist_roll", 0, normalize=False)
    print("已设 arm_wrist_roll P=0")
except Exception as e:
    print(f"设 P=0 失败: {e}")

# 3. 开扭矩
try:
    robot.bus.enable_torque(["arm_wrist_roll"])
    print("已开 arm_wrist_roll 扭矩")
except Exception as e:
    print(f"开扭矩失败: {e}")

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

try:
    robot.disconnect()
except Exception:
    pass
print("完成。")
