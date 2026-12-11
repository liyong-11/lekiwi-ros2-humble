#!/usr/bin/env python3
"""验证「开扭矩 + 低 P 增益」能否实现主臂被动遥操作（既松又能读位置）。

STS3215 扭矩关时不刷新 Present_Position；开扭矩会锁定。
解法：开扭矩，但把 P/I/D 增益降到极低，让舵机"有电但几乎不抵抗"，从而既能刷新位置又不会锁死。

流程：
  1. 连接主臂，记录当前 P/I/D 增益原始值
  2. 开扭矩（默认增益下舵机锁定，掰不动）
  3. 把 P 降到 2、I=0、D=0（低增益）
  4. 转动 shoulder_pan，读位置，观察是否更新 + 是否还松
  5. 恢复：关闭扭矩，恢复原始增益

注意：请轻柔操作，避免损伤。开扭矩低增益下舵机应该能掰动但有一定阻尼。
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

def read_gains(tag):
    out = {}
    for n in names:
        try:
            p = bus.sync_read('P_Coefficient', [n], normalize=False)[n]
            i = bus.sync_read('I_Coefficient', [n], normalize=False)[n]
            dd = bus.sync_read('D_Coefficient', [n], normalize=False)[n]
            out[n] = (p, i, dd)
        except Exception as e:
            out[n] = f'ERR:{e}'
    print(f'  [{tag}] 增益 (P,I,D):')
    for n in names:
        print(f'    {n:16s} {out[n]}')
    return out

# 1. 记录原始增益
print('=== 原始增益（扭矩关闭时读）===')
orig = read_gains('before')

# 2. 开扭矩
print()
print('=== 开启扭矩（保持默认增益，此时应锁定）===')
leader.enable_torque()
print('扭矩已开。试试掰 shoulder_pan（应该几乎掰不动，别硬掰），按回车...')
input()
read_pos('torque-on 默认增益')

# 3. 降低增益
print()
print('=== 降低 P/I/D 增益到 P=2, I=0, D=0 ===')
for n in names:
    try:
        bus.write('P_Coefficient', n, 2)
        bus.write('I_Coefficient', n, 0)
        bus.write('D_Coefficient', n, 0)
        print(f'  {n}: 已设 P=2 I=0 D=0')
    except Exception as e:
        print(f'  {n}: 设置失败 {e}')

print()
print('现在掰 shoulder_pan（应该比刚才松了），转动后停住，按回车...')
input()
read_pos('torque-on 低增益（转动后）')

# 4. 恢复
print()
print('=== 恢复：关闭扭矩 + 恢复原始增益 ===')
leader.disable_torque()
for n in names:
    if isinstance(orig.get(n), tuple):
        p, i, dd = orig[n]
        try:
            bus.write('P_Coefficient', n, p)
            bus.write('I_Coefficient', n, i)
            bus.write('D_Coefficient', n, dd)
        except Exception as e:
            print(f'  {n} 恢复失败: {e}')
print('已关闭扭矩并恢复增益。')
read_pos('恢复后')

leader.disconnect()
print('测试完成。')
