#!/usr/bin/env python3
"""对齐主臂和真机零位，并把偏移保存为 offset 文件（供 teleop_direct.py --offset 使用）。

用法：
    1. 插上主臂 + 真机，把两台臂摆成【相同的物理姿势】
    2. conda activate lekiwi_act
    3. python align_and_save.py
    4. 脚本读两边角度，算偏移，保存到 align_offset.json

之后运行遥操作：
    python teleop_direct.py --config .../runtime.json --max-step 5 --offset align_offset.json
"""

from pathlib import Path
import json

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

# 主臂 P=0 低增益 + 开扭矩（松 + 能读位置）
for n in ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']:
    leader.bus.write('P_Coefficient', n, 0, normalize=False)
    leader.bus.write('I_Coefficient', n, 0, normalize=False)
    leader.bus.write('D_Coefficient', n, 0, normalize=False)
leader.enable_torque()

# 真机也设 P=0 低增益 + 开扭矩，解锁真机，方便手动摆姿势对齐
# 注意：真机的扭矩方法在 bus 上（robot.bus.enable_torque()），不是 robot 对象上。
for name in robot.arm_motors:
    try:
        robot.bus.write('P_Coefficient', name, 0)
        robot.bus.write('I_Coefficient', name, 0)
        robot.bus.write('D_Coefficient', name, 0)
    except Exception as e:
        print(f"  真机 {name} 设增益失败: {e}")
robot.bus.enable_torque()
print("真机已解锁（P=0 低增益），现在可以手动摆真机。")

JOINT_PAIRS = [
    ("shoulder_pan", "arm_shoulder_pan"),
    ("shoulder_lift", "arm_shoulder_lift"),
    ("elbow_flex", "arm_elbow_flex"),
    ("wrist_flex", "arm_wrist_flex"),
    ("wrist_roll", "arm_wrist_roll"),
    ("gripper", "arm_gripper"),
]

print("=" * 60)
print("请确认【主臂】和【真机】已经摆成相同的物理姿势")
print("=" * 60)
input("摆好后按回车读取角度...")

leader_action = leader.get_action()
robot_present = robot.bus.sync_read("Present_Position", robot.arm_motors)

print()
print(f"{'关节':<16} {'主臂(度)':>10} {'真机(度)':>10} {'偏移(真机-主臂)':>16}")
print("-" * 60)
offsets = {}
for lname, rname in JOINT_PAIRS:
    lval = leader_action[f"{lname}.pos"]
    rval = robot_present[rname]
    offset = rval - lval
    offsets[lname] = round(offset, 2)
    print(f"{lname:<16} {lval:>10.1f} {rval:>10.1f} {offset:>16.2f}")

# 保存到文件
out = Path(__file__).parent / "align_offset.json"
out.write_text(json.dumps(offsets, indent=4))
print()
print(f"✅ 偏移已保存到: {out}")
print()
print("之后运行遥操作（用 --offset 加载这个文件）：")
print("  python teleop_direct.py --config /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/config/runtime.json --max-step 5 --offset align_offset.json")

try:
    robot.disconnect()
except Exception:
    pass
try:
    leader.disconnect()
except Exception:
    pass
print("完成。")
