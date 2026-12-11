#!/usr/bin/env python3
"""测量主臂和真机当前角度，用于计算软偏移对齐。

用法：
    1. 把【主臂】和【真机】摆成"相同的物理姿势"（目视对齐）
    2. 运行本脚本，它会读出两边的角度并算出差值
    3. 把差值填进 teleop_direct.py 的 OFFSET_MAP

    conda activate lekiwi_act
    python measure_alignment.py
"""

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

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

# 低增益 + 开扭矩让主臂能读位置（P=0 让主臂松，方便摆姿势）
for n in ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']:
    leader.bus.write('P_Coefficient', n, 0, normalize=False)
    leader.bus.write('I_Coefficient', n, 0, normalize=False)
    leader.bus.write('D_Coefficient', n, 0, normalize=False)
leader.enable_torque()

# 关节对应关系（主臂 -> 真机）
JOINT_PAIRS = [
    ("shoulder_pan", "arm_shoulder_pan"),
    ("shoulder_lift", "arm_shoulder_lift"),
    ("elbow_flex", "arm_elbow_flex"),
    ("wrist_flex", "arm_wrist_flex"),
    ("wrist_roll", "arm_wrist_roll"),
    ("gripper", "arm_gripper"),
]

print("=== 请确认主臂和真机已摆成相同姿势 ===")
input("摆好后按回车读取角度...")

leader_action = leader.get_action()
robot_present = robot.bus.sync_read("Present_Position", robot.arm_motors)

print()
print(f"{'关节':<16} {'主臂(度)':>10} {'真机(度)':>10} {'偏移=真机-主臂':>16}")
print("-" * 60)
offsets = {}
for lname, rname in JOINT_PAIRS:
    lval = leader_action[f"{lname}.pos"]
    rval = robot_present[rname]
    offset = rval - lval
    offsets[lname] = offset
    print(f"{lname:<16} {lval:>10.1f} {rval:>10.1f} {offset:>16.1f}")

print()
print("=== 可直接填入 OFFSET_MAP 的偏移值 ===")
for lname in JOINT_PAIRS:
    print(f'    "{lname[0] if False else lname}": {offsets[lname]:.1f},')

robot.disconnect()
leader.disconnect()
print("完成。")
