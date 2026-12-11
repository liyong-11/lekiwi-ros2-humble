#!/usr/bin/env python3
"""独立测试：真机 LeKiwi 能否被正常命令、正常运动。

用途：区分"真机锁死"到底是【真机本身异常】还是【零位偏移导致的错误命令】。

用法：
    conda activate lekiwi_act
    python diag_robot_move.py
"""

import time
from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

robot = LeKiwi(LeKiwiConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='lekiwi', use_degrees=True, use_base=False,
    max_relative_target=10.0,  # 启用真机内置安全钳制
))
robot.connect(calibrate=False)
print('真机已连接。')

# 读当前位置
present = robot.bus.sync_read("Present_Position", robot.arm_motors)
print('当前真机位置（度）:')
for k, v in present.items():
    print(f'  {k} = {v:.1f}')

# 读标定一致性
print()
print('真机 is_calibrated =', robot.is_calibrated)

print()
print('=== 测试：命令真机小幅运动（每个关节 ±3°，用内置钳制保证安全）===')
# 用 send_action 发一个小幅动作（基于当前位置偏移）
action = {f'{k}.pos': v + 3.0 for k, v in present.items()}
print('发送动作:', {k: round(v, 1) for k, v in action.items()})
try:
    sent = robot.send_action(action)
    print('实际发送:', {k: round(v, 1) for k, v in sent.items()})
    print('等待 2 秒观察真机是否动了...')
    time.sleep(2)
    # 再读一次位置
    after = robot.bus.sync_read("Present_Position", robot.arm_motors)
    print('运动后位置:')
    for k, v in after.items():
        print(f'  {k} = {v:.1f} (变化 {v - present[k]:+.1f})')
except Exception as e:
    print(f'发送失败: {type(e).__name__}: {e}')

robot.disconnect()
print('完成。')
