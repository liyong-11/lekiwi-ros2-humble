#!/usr/bin/env python3
"""解锁真机：开低增益(P=0) + 开扭矩，让真机变松、可手动掰动，同时位置可实时读取。

用于：真机锁死时，松开真机以便手动摆姿势做零位对齐。

用法：
    conda activate lekiwi_act
    python unlock_robot.py
"""

from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

robot = LeKiwi(LeKiwiConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='lekiwi', use_degrees=True, use_base=False,
))
robot.connect(calibrate=False)

# 真机手臂 6 个舵机设 P=0 低增益，开扭矩，让真机松（但位置可读）
arm_motors = robot.arm_motors  # 例如 {'arm_shoulder_pan': (id, model), ...}
for name in arm_motors:
    try:
        robot.bus.write('P_Coefficient', name, 0)
        robot.bus.write('I_Coefficient', name, 0)
        robot.bus.write('D_Coefficient', name, 0)
    except Exception as e:
        print(f"  设置 {name} 增益失败: {e}")

robot.enable_torque()

print("真机已解锁：P=0 低增益 + 开扭矩，现在可以手动摆真机了。")
print("当前真机角度：")
present = robot.bus.sync_read("Present_Position", robot.arm_motors)
for k, v in present.items():
    print(f"  {k:<20} {v:>8.1f}°")

print()
print("现在你可以手动把真机摆到任意姿势（很松）。")
print("摆好后不要关闭本脚本，另开终端跑 align_and_save.py，或直接读角度对齐主臂。")
print("按 Ctrl+C 退出（会断开，真机可能再次锁住，属正常）。")

try:
    import time
    while True:
        time.sleep(1)
except KeyboardInterrupt:
    print("\n退出。")
finally:
    try:
        robot.disconnect()
    except Exception:
        pass
