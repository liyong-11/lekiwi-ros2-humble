#!/usr/bin/env python3
"""用正确的标定文件 lekiwi.json 覆盖真机 EEPROM 中的废标定。

背景：真机 EEPROM 里存的是之前"读数冻结时标出来的废标定"（range_min≈range_max 死区间），
导致真机 position limit 被锁死、真机"锁死/不动"。标定文件 lekiwi.json 是正确的，
本脚本把文件值写回真机 EEPROM。

用法：
    conda activate lekiwi_act
    python fix_robot_calib.py
"""

import json
from pathlib import Path

from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig
from lerobot.motors import MotorCalibration

robot = LeKiwi(LeKiwiConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='lekiwi', use_degrees=True, use_base=False,
))
robot.connect(calibrate=False)
bus = robot.bus

calib_path = Path.home() / '.cache/huggingface/lerobot/calibration/robots/lekiwi/lekiwi.json'
file_cal = json.loads(calib_path.read_text())

names = ['arm_shoulder_pan', 'arm_shoulder_lift', 'arm_elbow_flex',
         'arm_wrist_flex', 'arm_wrist_roll', 'arm_gripper']

calibration = {
    n: MotorCalibration(
        id=file_cal[n]['id'],
        drive_mode=file_cal[n]['drive_mode'],
        homing_offset=file_cal[n]['homing_offset'],
        range_min=file_cal[n]['range_min'],
        range_max=file_cal[n]['range_max'],
    )
    for n in names
}

print('=== 将写入真机 EEPROM 的标定值 ===')
for n in names:
    c = calibration[n]
    print(f'{n:20s} id={c.id} homing_offset={c.homing_offset} range=[{c.range_min},{c.range_max}]')

# 写 EEPROM（需关扭矩）
bus.disable_torque()
bus.write_calibration(calibration)
print()
print('✅ 已写入真机 EEPROM。')

# 验证
print('=== 验证：重新读真机 EEPROM ===')
actual = bus.read_calibration()
for n in names:
    a = actual[n]
    f = file_cal[n]
    ok = (a.homing_offset == f['homing_offset'] and
          a.range_min == f['range_min'] and a.range_max == f['range_max'])
    print(f'{n:20s} {"✅ 一致" if ok else "❌ 仍不一致"}')

robot.disconnect()
print('完成。')
