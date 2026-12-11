#!/usr/bin/env python3
"""夹爪对齐测试（不改真机增益）。

真机保持 connect() 后的默认增益（P=16），直接驱动夹爪到 0/50/100，
量出真机夹爪"闭合/张开"对应的读数；再量主臂夹爪"捏紧/张开"的读数。
两边对比后即可算出 gripper 的偏移/比例。

用法：
    conda activate lekiwi_act
    python diag_gripper3.py
"""

import time

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

robot = LeKiwi(LeKiwiConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='lekiwi', use_degrees=True, use_base=False,
))
robot.connect(calibrate=False)   # 不改真机增益，保持默认 P=16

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


def robot_gripper():
    return robot.bus.sync_read("Present_Position", ["arm_gripper"])["arm_gripper"]


def leader_gripper():
    return leader.get_action()["gripper.pos"]


print("=" * 60)
print("真机夹爪：保持默认增益，直接驱动。请观察真机夹爪的开合。")
print("=" * 60)
print(f"初始：真机夹爪读数 = {robot_gripper():.2f}")

robot_readings = {}
for tag, goal in [("闭合(0)", 0.0), ("一半(50)", 50.0), ("张开(100)", 100.0)]:
    robot.bus.write("Goal_Position", "arm_gripper", goal, normalize=True)
    time.sleep(1.5)
    v = robot_gripper()
    robot_readings[goal] = v
    print(f"  下 goal={tag:<10} → 真机夹爪读数 = {v:.2f}")

print()
print("=" * 60)
print("主臂夹爪：请按提示操作主臂夹爪（此时真机夹爪不动）。")
print("=" * 60)
input(">>> 1) 把【主臂夹爪完全捏紧】，按回车...")
l_closed = leader_gripper()
print(f"  主臂夹爪(捏紧) 读数 = {l_closed:.2f}")

input(">>> 2) 把【主臂夹爪完全张开】，按回车...")
l_open = leader_gripper()
print(f"  主臂夹爪(张开) 读数 = {l_open:.2f}")

print()
print("=" * 60)
print("汇总")
print("=" * 60)
print(f"  主臂：捏紧 = {l_closed:.2f}   张开 = {l_open:.2f}")
print(f"  真机：goal 0  → {robot_readings[0.0]:.2f}   goal 100 → {robot_readings[100.0]:.2f}")
print()
print("请对照肉眼观察回答：")
print("  a) 真机夹爪在 goal=0 时是完全闭合吗？goal=100 时是完全张开吗？")
print("  b) 真机夹爪开合过程中，读数是否跟着变？")

try:
    robot.disconnect()
except Exception:
    pass
try:
    leader.disconnect()
except Exception:
    pass
print("完成。")
