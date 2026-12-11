#!/usr/bin/env python3
"""对比真机 LeKiwi EEPROM 实际标定值 vs 标定文件。"""
import json
from pathlib import Path

from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

robot = LeKiwi(LeKiwiConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='lekiwi', use_degrees=True, use_base=False,
))
robot.connect(calibrate=False)
bus = robot.bus
names = ['arm_shoulder_pan', 'arm_shoulder_lift', 'arm_elbow_flex',
         'arm_wrist_flex', 'arm_wrist_roll', 'arm_gripper']

print('=== 真机 EEPROM 实际值 ===')
actual = bus.read_calibration()
for n in names:
    c = actual[n]
    print(f'{n:20s} id={c.id} homing_offset={c.homing_offset} range=[{c.range_min},{c.range_max}] drive_mode={c.drive_mode}')

print()
print('=== 标定文件值 ===')
calib_path = Path.home() / '.cache/huggingface/lerobot/calibration/robots/lekiwi/lekiwi.json'
print(f'路径: {calib_path}')
file_cal = json.loads(calib_path.read_text())
for n in names:
    c = file_cal[n]
    print(f'{n:20s} id={c["id"]} homing_offset={c["homing_offset"]} range=[{c["range_min"]},{c["range_max"]}] drive_mode={c["drive_mode"]}')

print()
print('=== 差异 ===')
mismatch = False
for n in names:
    a = actual[n]
    f = file_cal[n]
    diffs = []
    if a.homing_offset != f['homing_offset']:
        diffs.append(f'homing_offset: EEPROM={a.homing_offset} vs 文件={f["homing_offset"]}')
    if a.range_min != f['range_min'] or a.range_max != f['range_max']:
        diffs.append(f'range: EEPROM=[{a.range_min},{a.range_max}] vs 文件=[{f["range_min"]},{f["range_max"]}]')
    if a.drive_mode != f['drive_mode']:
        diffs.append(f'drive_mode: EEPROM={a.drive_mode} vs 文件={f["drive_mode"]}')
    if diffs:
        mismatch = True
        print(f'{n:20s} ❌ ' + '; '.join(diffs))
    else:
        print(f'{n:20s} ✅ 一致')

print()
if not mismatch:
    print('真机所有关节标定一致。')
else:
    print('真机存在不一致。')

robot.disconnect()
