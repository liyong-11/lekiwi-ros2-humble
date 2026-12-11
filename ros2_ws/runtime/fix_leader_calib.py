#!/usr/bin/env python3
"""把标定文件 so101_leader1.json 的正确值写回主臂舵机 EEPROM。

背景：主臂舵机 EEPROM 里的标定值被写错（接近真机的值），
      导致 is_calibrated 校验失败。用标定文件的正确值覆盖。

用法：
    python fix_leader_calib.py [--dry-run]

--dry-run: 只打印将写入的值，不真正写入。
"""

import argparse
import json
from pathlib import Path

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

parser = argparse.ArgumentParser()
parser.add_argument("--dry-run", action="store_true", help="只打印，不写入")
args = parser.parse_args()

calib_path = Path.home() / '.cache/huggingface/lerobot/calibration/teleoperators/so_leader/so101_leader1.json'
file_cal = json.loads(calib_path.read_text())

leader = SO101Leader(SO101LeaderConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='so101_leader1', use_degrees=True,
))
leader.connect(calibrate=False)
bus = leader.bus

# 用标定文件的正确值构造 MotorCalibration 对象
from lerobot.motors import MotorCalibration

calibration = {
    name: MotorCalibration(
        id=file_cal[name]["id"],
        drive_mode=file_cal[name]["drive_mode"],
        homing_offset=file_cal[name]["homing_offset"],
        range_min=file_cal[name]["range_min"],
        range_max=file_cal[name]["range_max"],
    )
    for name in file_cal
}

print('=== 将写入主臂舵机 EEPROM 的标定值 ===')
for n, c in calibration.items():
    print(f'{n:16s} id={c.id} homing_offset={c.homing_offset} range=[{c.range_min},{c.range_max}] drive_mode={c.drive_mode}')

if args.dry_run:
    print('\n[dry-run] 未真正写入。去掉 --dry-run 再运行以真正写入。')
else:
    # 写入前需要关闭扭矩（Feetech 写 EEPROM 要求扭矩关）
    bus.disable_torque()
    bus.write_calibration(calibration)
    print('\n✅ 已写入主臂舵机 EEPROM。')

leader.disconnect()
print('完成。')
