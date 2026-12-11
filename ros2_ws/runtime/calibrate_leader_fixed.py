#!/usr/bin/env python3
"""SO-101 主臂专用标定（解决 STS3215 扭矩关时不刷新位置的 bug）。

lerobot 默认 record_calibration 会 disable_torque，导致 STS3215 位置冻结、标定全错。
本脚本在【开扭矩 + 低增益】状态下标定，保证读到的位置实时更新。

流程：
  1. 连接主臂
  2. 设低增益(P=2) + 开扭矩（此时舵机松、能掰动、位置会更新）
  3. 摆中位 -> 记录 homing offset
  4. 逐关节扫行程 -> 记录 range_min/max
  5. 写入舵机 EEPROM + 标定文件

用法：
    python calibrate_leader_fixed.py
"""

from pathlib import Path

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
from lerobot.motors import MotorCalibration

LOW_GAIN_P = 0
LOW_GAIN_I = 0
LOW_GAIN_D = 0

leader = SO101Leader(SO101LeaderConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C94082806-if00',
    id='so101_leader1', use_degrees=True,
))
leader.connect(calibrate=False)
bus = leader.bus
names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']

# 1. 先复位 position limit 到全范围，解除废标定造成的"锁死"
#    （之前的废标定把 Min/Max_Position_Limit 写成了近乎相等的死区间，
#      导致舵机"很紧、掰不动"。必须先复位才能自由掰动。）
print('=== 复位 position limit（解除锁死）+ 设低增益 + 开扭矩 ===')
bus.disable_torque()
bus.reset_calibration(names)
for n in names:
    bus.write('P_Coefficient', n, LOW_GAIN_P, normalize=False)
    bus.write('I_Coefficient', n, LOW_GAIN_I, normalize=False)
    bus.write('D_Coefficient', n, LOW_GAIN_D, normalize=False)
bus.set_operating_mode('position')
bus.enable_torque()
print(f'已复位 position limit、设低增益(P={LOW_GAIN_P})并开扭矩。舵机现在应该松、且位置会实时更新。')
print()

# 2. 摆中位 -> 读当前位置（开扭矩，位置实时）
input('请把所有关节摆到【行程中位】，然后按回车记录零点...')
mid_positions = bus.sync_read('Present_Position', names, normalize=False)
print('中位原始位置:', mid_positions)

# 手动计算 homing offset（复刻 set_half_turn_homings 的逻辑，但用开扭矩时读到的实时位置）。
# Feetech: present = actual - offset（sign 为负），half_turn = 2047（12-bit 编码器）。
# 参考 lerobot._get_half_turn_homings: offset = sign * (half_turn - position)，sign = -1。
resolution = bus.resolution('sts3215')  # 4096
half_turn = (resolution - 1) // 2  # 2047
homing_offsets = {}
for n in names:
    # Feetech homing_offset_sign 通常为 -1（present = actual - offset）
    # offset = sign * (half_turn - position) = -(2047 - position) = position - 2047
    offset = int(mid_positions[n]) - half_turn
    # sign-magnitude 范围 [-2047, 2047]
    offset = max(-2047, min(2047, offset))
    homing_offsets[n] = offset
print('homing offsets:', homing_offsets)

# 写 homing offset 到 EEPROM（需关扭矩），之后重新开扭矩供扫行程
bus.disable_torque()
for n in names:
    bus.write('Homing_Offset', n, homing_offsets[n], normalize=False)
bus.enable_torque()
print()

# 3. 扫行程 -> range（开扭矩，位置实时）
full_turn = ['wrist_roll']  # wrist_roll 是整圈电机
recorded = [n for n in names if n not in full_turn]
print(f'请逐个关节【缓慢扫过完整机械行程】（{recorded}），不要顶到结构。')
print('扫完后按回车停止...')
range_mins, range_maxes = bus.record_ranges_of_motion(recorded)
for n in full_turn:
    range_mins[n] = 0
    range_maxes[n] = bus.resolution('sts3215') - 1

# 4. 构造标定并写入
calibration = {
    n: MotorCalibration(
        id=bus.motors[n].id,
        drive_mode=0,
        homing_offset=int(homing_offsets[n]),
        range_min=int(range_mins[n]),
        range_max=int(range_maxes[n]),
    )
    for n in names
}

print()
print('=== 标定结果（将写入）===')
for n in names:
    c = calibration[n]
    print(f'{n:16s} id={c.id} homing_offset={c.homing_offset} range=[{c.range_min},{c.range_max}]')

# 写 EEPROM（需关扭矩）
bus.disable_torque()
bus.write_calibration(calibration)

# 手动写标定文件到磁盘（write_calibration 不保存文件，需自己写）
import json
calib_path = Path.home() / '.cache/huggingface/lerobot/calibration/teleoperators/so_leader/so101_leader1.json'
calib_json = {
    n: {
        "id": calibration[n].id,
        "drive_mode": calibration[n].drive_mode,
        "homing_offset": calibration[n].homing_offset,
        "range_min": calibration[n].range_min,
        "range_max": calibration[n].range_max,
    }
    for n in names
}
calib_path.parent.mkdir(parents=True, exist_ok=True)
calib_path.write_text(json.dumps(calib_json, indent=4))
print()
print('✅ 已写入舵机 EEPROM 和标定文件：')
print(f'   {calib_path}')

leader.disconnect()
print('标定完成。')
