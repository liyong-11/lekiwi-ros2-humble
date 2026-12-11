#!/usr/bin/env python3
"""验证 STS3215 在扭矩关闭时是否停止刷新 Present_Position。

假设：主臂被动遥操作时扭矩被关闭（SOLeader.configure -> disable_torque），
      STS3215 在扭矩关时可能不刷新位置反馈，导致读数冻结。

流程：
  1. 连接主臂（扭矩此时是关的）
  2. 读位置
  3. 手动 enable_torque（舵机会锁定并保持当前位置，掰不动是正常的）
  4. 再读位置，观察是否开始更新
  5. 立即 disable_torque 恢复

注意：开扭矩期间舵机会锁定，请不要强行掰动，避免损伤。
"""

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

leader = SO101Leader(SO101LeaderConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='so101_leader1', use_degrees=True,
))
leader.connect(calibrate=False)
bus = leader.bus
names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']

def read_pos(tag):
    d = bus.sync_read('Present_Position', names, normalize=False)
    print(f'  [{tag}] ' + ' '.join(f'{n}={v}' for n, v in d.items()))

print('=== 扭矩关闭时（当前状态）===')
read_pos('torque-off #1')

print()
print('现在【轻轻】转动 shoulder_pan，然后按回车（扭矩还是关的）...')
input()
read_pos('torque-off #2（转动后）')

print()
print('=== 手动开启扭矩 ===')
leader.enable_torque()
print('扭矩已开启。舵机现在应该锁定了。')
print('此时【轻轻】转动 shoulder_pan（会有阻力，别硬掰），然后按回车...')
input()
read_pos('torque-on（转动后）')

print()
print('=== 恢复：关闭扭矩 ===')
leader.disable_torque()
print('扭矩已关闭。')
read_pos('torque-off #3（恢复后）')

leader.disconnect()
print('测试完成。')
