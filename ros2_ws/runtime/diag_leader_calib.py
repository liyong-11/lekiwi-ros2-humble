#!/usr/bin/env python3
"""对比主臂舵机 EEPROM 实际标定值 vs 标定文件，找出不匹配项。"""
import json
from pathlib import Path

from contextlib import ExitStack

from hardware_tools import connected_bus, load_config, make_leader, preview_tool, tool_parser

def main():
    parser = tool_parser(__doc__)
    args = parser.parse_args()
    cfg = load_config(args.config)
    if preview_tool(args, cfg, 'leader'):
        return
    with ExitStack() as stack:
        leader = make_leader(cfg)
        stack.enter_context(connected_bus(leader))

        bus = leader.bus
        names = ['shoulder_pan', 'shoulder_lift', 'elbow_flex', 'wrist_flex', 'wrist_roll', 'gripper']

        # 读舵机 EEPROM 实际值
        print('=== 舵机 EEPROM 实际值 ===')
        actual = bus.read_calibration()
        for n in names:
            c = actual[n]
            print(f'{n:16s} id={c.id} homing_offset={c.homing_offset} range=[{c.range_min},{c.range_max}] drive_mode={c.drive_mode}')

        # 读标定文件
        print()
        print('=== 标定文件值 ===')
        calib_path = leader.calibration_fpath
        print(f'路径: {calib_path}')
        file_cal = json.loads(calib_path.read_text())
        for n in names:
            c = file_cal[n]
            print(f'{n:16s} id={c["id"]} homing_offset={c["homing_offset"]} range=[{c["range_min"]},{c["range_max"]}] drive_mode={c["drive_mode"]}')

        # 对比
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
                print(f'{n:16s} ❌ ' + '; '.join(diffs))
            else:
                print(f'{n:16s} ✅ 一致')

        print()
        if not mismatch:
            print('所有关节标定一致。')
        else:
            print('存在不一致，需要重新标定或修复标定文件。')


if __name__ == "__main__":
    main()
