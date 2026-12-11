#!/usr/bin/env python3
"""诊断主臂和真机的夹爪（gripper）开合是否一致、方向是否反了。

用法：
    conda activate lekiwi_act
    python diag_gripper.py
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

# 主臂 P=0 低增益 + 开扭矩
for n in ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']:
    leader.bus.write('P_Coefficient', n, 0, normalize=False)
    leader.bus.write('I_Coefficient', n, 0, normalize=False)
    leader.bus.write('D_Coefficient', n, 0, normalize=False)
leader.bus.enable_torque()

# 真机 P=0 低增益 + 开扭矩（松）
for name in robot.arm_motors:
    robot.bus.write('P_Coefficient', name, 0)
    robot.bus.write('I_Coefficient', name, 0)
    robot.bus.write('D_Coefficient', name, 0)
robot.bus.enable_torque()


def read_grippers(tag):
    la = leader.get_action()
    rp = robot.bus.sync_read("Present_Position", robot.arm_motors)
    lv = la["gripper.pos"]
    rv = rp["arm_gripper"]
    print(f"[{tag}] 主臂 gripper={lv:8.2f}°   真机 arm_gripper={rv:8.2f}°   差={rv-lv:8.2f}")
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
print(f"  主臂：夹紧={l_closed:.1f}°  张开={l_open:.1f}°  → {'夹紧角度更大' if l_closed > l_open else '张开角度更大'}")
print(f"  真机：夹紧={r_closed:.1f}°  张开={r_open:.1f}°  → {'夹紧角度更大' if r_closed > r_open else '张开角度更大'}")

# 判断方向是否反了
leader_dir = "夹紧>张开" if l_closed > l_open else "张开>夹紧"
robot_dir = "夹紧>张开" if r_closed > r_open else "张开>夹紧"
if leader_dir == robot_dir:
    print(f"  → 方向一致（都 {leader_dir}），SIGN 应为 +1")
else:
    print(f"  → ⚠️ 方向相反！主臂{leader_dir}，真机{robot_dir}，SIGN 应为 -1")
    print("     需在 teleop_direct.py 的 SIGN_MAP 里把 gripper 改成 -1.0")

print()
print("注意：主臂夹爪和真机夹爪的机械结构不同，'角度'不是同一物理含义。")
print("如果两边开合方向一致，但物理开口不一致，那是机械差异，")
print("可考虑给 gripper 加一个固定偏移，或接受这个差异。")

try:
    robot.disconnect()
except Exception:
    pass
try:
    leader.disconnect()
except Exception:
    pass
print("完成。")
