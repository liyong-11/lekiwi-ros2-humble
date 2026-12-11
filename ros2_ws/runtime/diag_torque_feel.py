#!/usr/bin/env python3
"""诊断：关扭矩后主臂是否变松。

用途：区分"紧"到底是【扭矩开启导致的正常阻力】还是【机械/锁死问题】。

用法：
    conda activate lekiwi_act
    python diag_torque_feel.py
"""

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

leader = SO101Leader(SO101LeaderConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C94082806-if00',
    id='so101_leader1', use_degrees=True,
))
leader.connect(calibrate=False)
bus = leader.bus
names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']

# 复位 limit + 低增益
bus.disable_torque()
bus.reset_calibration(names)
for n in names:
    bus.write('P_Coefficient', n, 2, normalize=False)
    bus.write('I_Coefficient', n, 0, normalize=False)
    bus.write('D_Coefficient', n, 0, normalize=False)
bus.set_operating_mode('position')

print('=== 当前状态：扭矩【已关闭】 ===')
print('现在请用手掰主臂各关节，感受松紧，然后按回车...')
input()

print()
print('=== 现在【开启扭矩】(P=2 低增益) ===')
bus.enable_torque()
print('再掰一下，感受和刚才的差别，然后按回车...')
input()

print()
print('=== 现在【彻底关扭矩】恢复自由 ===')
bus.disable_torque()
print('已关扭矩。主臂应该完全松了。')

leader.disconnect()
print('完成。')
