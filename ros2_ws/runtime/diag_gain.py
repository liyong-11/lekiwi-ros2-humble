#!/usr/bin/env python3
"""诊断：确认主臂舵机的 P/I/D 增益能否正确写入低值。

用法：
    conda activate lekiwi_act
    python diag_gain.py
"""

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

leader = SO101Leader(SO101LeaderConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C94082806-if00',
    id='so101_leader1', use_degrees=True,
))
leader.connect(calibrate=False)
bus = leader.bus
names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']

print('=== connect 后（未改）增益 ===')
for n in names:
    p = bus.read('P_Coefficient', n, normalize=False)
    i = bus.read('I_Coefficient', n, normalize=False)
    d = bus.read('D_Coefficient', n, normalize=False)
    print(f'{n:16s} P={p} I={i} D={d}')

print()
print('=== 尝试写 P=2, I=0, D=0 ===')
for n in names:
    bus.write('P_Coefficient', n, 2, normalize=False)
    bus.write('I_Coefficient', n, 0, normalize=False)
    bus.write('D_Coefficient', n, 0, normalize=False)

print('=== 写后读回 ===')
for n in names:
    p = bus.read('P_Coefficient', n, normalize=False)
    i = bus.read('I_Coefficient', n, normalize=False)
    d = bus.read('D_Coefficient', n, normalize=False)
    print(f'{n:16s} P={p} I={i} D={d}')

leader.disconnect()
print('完成。')
