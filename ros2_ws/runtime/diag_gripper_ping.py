#!/usr/bin/env python3
"""用 rustypot 便捷方法正确 ping 真机 ID 1~9，判断夹爪(ID 6)是否在线/异常。

用法：
    conda activate lekiwi_act
    python diag_gripper_ping.py
"""

import rustypot

port = '/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00'
_, definition = rustypot.find_model("sts3215")

defs = {i: definition for i in range(1, 10)}
bus = rustypot.Bus(port, 1_000_000, 0.1, defs)

print("逐个读真机 ID 1~9（夹爪是 ID 6）：")
for i in range(1, 10):
    try:
        pos = bus.read_present_position(i)
        torque = bus.read_torque_enable(i)
        lock = bus.read_lock(i)
        print(f"  ID={i}: pos={pos}  torque_enable={torque}  lock={lock}")
    except Exception as e:
        print(f"  ID={i}: ❌ 无响应 ({type(e).__name__}: {e})")

print()
print("对比：ID 1~5 是手臂关节，ID 6 是夹爪，ID 7~9 是轮子。")
print("如果 ID 6 的 pos/torque 和其他 ID 明显不同，或夹爪 lock=1（锁住），就是夹爪的问题。")

try:
    bus.close()
except Exception:
    pass
