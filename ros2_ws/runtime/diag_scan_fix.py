#!/usr/bin/env python3
"""诊断：验证「P=0 + 开扭矩」能否既读位置又自由扫行程。

背景：标定扫行程时，如果 torque on + position 模式，舵机会用 goal 拉回 2047，
导致 range 测成死区间（如 shoulder_lift [2045,2048]）。

本脚本测试把 P 降到 0（甚至 0），看舵机是否：
  1. 能被自由掰动（不被吸住）
  2. 位置读数实时更新

用法：
    conda activate lekiwi_act
    python diag_scan_fix.py
"""

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

leader = SO101Leader(SO101LeaderConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C94082806-if00',
    id='so101_leader1', use_degrees=True,
))
leader.connect(calibrate=False)
bus = leader.bus
names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']

# 复位 position limit + 设 P=0
print('=== 复位 limit + 设 P=0, I=0, D=0 ===')
bus.disable_torque()
bus.reset_calibration(names)
for n in names:
    bus.write('P_Coefficient', n, 0, normalize=False)
    bus.write('I_Coefficient', n, 0, normalize=False)
    bus.write('D_Coefficient', n, 0, normalize=False)
bus.set_operating_mode('position')
bus.enable_torque()

# 读当前 goal position，看是不是卡在 2047
print()
print('=== 当前 Goal_Position 与 Present_Position ===')
for n in names:
    goal = bus.read('Goal_Position', n, normalize=False)
    present = bus.read('Present_Position', n, normalize=False)
    print(f'{n:16s} goal={goal} present={present}')

print()
print('现在请【用力扫 shoulder_lift 关节】看位置是否变化、是否被吸住。')
print('扫 5 秒后自动打印前后对比...')
import time
before = {n: bus.read('Present_Position', n, normalize=False) for n in names}
time.sleep(5)
after = {n: bus.read('Present_Position', n, normalize=False) for n in names}
print()
print('=== 5秒前后对比（看 shoulder_lift 是否变了）===')
for n in names:
    delta = after[n] - before[n]
    flag = '✅变了' if delta != 0 else '❌冻结'
    print(f'{n:16s} before={before[n]} after={after[n]} delta={delta:>5} {flag}')

leader.disconnect()
print('完成。')
