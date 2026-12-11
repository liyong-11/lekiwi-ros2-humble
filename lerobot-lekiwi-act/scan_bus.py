#!/usr/bin/env python
"""独立扫描主臂舵机总线：找出 /dev/ttyACM0 上所有真实响应的舵机 ID。

用途：当 teleop_leader.py 报 "Missing motor IDs" 时，用 rustypot 的
broadcast_scan / scan 直接扫总线，看哪些舵机实际在线、真实 ID 是什么，
以判断是「掉线」还是「ID 被改乱」。

用法：
    conda activate lekiwi_act
    python scan_bus.py /dev/ttyACM0
"""

import sys

import rustypot


def scan(port: str, baudrate: int = 1_000_000) -> None:
    # STS3215 的 definition（与 lerobot motors_bus.py 一致）
    model_nb, definition = rustypot.find_model("sts3215")
    print(f"STS3215 模型号(model_number) = {model_nb}")

    bus = rustypot.Bus(port, baudrate, 0.05, {})  # 空 definitions，仅用于扫描
    try:
        # 1) 广播 ping 扫描（支持 broadcast ping 的舵机可一次扫出全部在线 ID）
        try:
            found = bus.broadcast_scan(definition)
            print(f"\n[broadcast_scan] 在线舵机 (id -> model_number): {found}")
        except Exception as e:
            print(f"\n[broadcast_scan] 失败(可能不支持广播): {e!r}")
            found = None

        # 2) 逐个 ID 扫描（1~12 范围，覆盖可能的 ID 被改的情况）
        print("\n[scan] 逐个 ID 扫描 (1~12):")
        for i in range(1, 13):
            try:
                r = bus.scan(definition, ids=[i])
                print(f"  id={i:2d} -> {r}")
            except Exception as e:
                print(f"  id={i:2d} -> 异常 {e!r}")
    finally:
        bus.close()


if __name__ == "__main__":
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyACM0"
    baud = int(sys.argv[2]) if len(sys.argv) > 2 else 1_000_000
    scan(port, baud)
