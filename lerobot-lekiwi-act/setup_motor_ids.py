#!/usr/bin/env python
"""独立重刷主臂 SO-101 舵机 ID（支持每次断电重连）。

背景：控制板 USB 与舵机共用一个电源，断电换电机时 /dev/ttyACM0 会消失，
导致 lerobot-setup-motors（全程保持串口连接）报 RuntimeError: I/O error 崩溃。

本脚本为每个电机做一次「上电 → 开串口 → 扫描 → 改 ID → 验证 → 关串口」的
独立生命周期，允许每次换电机都断电。刷写顺序与原脚本一致（倒序，末端→底座）。

目标 ID 映射（SO-101 主臂）：
    6 = gripper       (夹爪)
    5 = wrist_roll    (腕部滚动)
    4 = wrist_flex    (腕部俯仰)
    3 = elbow_flex    (肘部)
    2 = shoulder_lift (肩部)
    1 = shoulder_pan  (底座)

用法：
    conda activate lekiwi_act
    python setup_motor_ids.py /dev/ttyACM0

操作节奏（每个电机）：
    1. 脚本提示「接上 XX 电机并上电，然后回车」
    2. 你先断电 -> 把该电机接到控制板的 A 口或 B 口（任一口），
       并确保另一个口空着 -> 上电 -> 按回车
    3. 脚本自动扫描、改 ID、验证
    4. 打印结果后提示下一个，重复

说明：控制板（Waveshare Bus Servo Adapter A）顶部有两个舵机接口 A/B，
但只有一个 USB 串口 /dev/ttyACM0，因此刷 ID 时务必只接一个电机、另一口空着。
"""

import sys
import time

import rustypot

PORT_DEFAULT = "/dev/ttyACM0"
BAUDRATE = 1_000_000  # STS3215 出厂波特率即 1M，与 default_baudrate 相同

# 刷写顺序：倒序（末端 -> 底座），与 lerobot-setup-motors 一致
MOTORS = [
    ("gripper", 6),
    ("wrist_roll", 5),
    ("wrist_flex", 4),
    ("elbow_flex", 3),
    ("shoulder_lift", 2),
    ("shoulder_pan", 1),
]

MODEL_NUMBER = 777  # STS3215 的 model_number


def wait_for_port(port: str, timeout: float = 30.0) -> None:
    """等待串口设备出现（断电重插后 /dev/ttyACM0 会短暂消失）。"""
    import os

    start = time.time()
    while not os.path.exists(port):
        if time.time() - start > timeout:
            raise RuntimeError(f"等待串口 {port} 超时（{timeout}s），请确认控制板已上电、USB 已插好。")
        time.sleep(0.2)


def scan_single(bus: rustypot.Bus, definition) -> dict:
    """扫描总线上唯一电机的 (id -> model_number)。"""
    try:
        found = bus.broadcast_scan(definition)
        if found:
            return found
    except Exception as e:
        print(f"  [broadcast_scan] 失败: {e!r}")
    return bus.scan(definition)


def setup_one(name: str, target_id: int, port: str) -> bool:
    """给单个电机刷 ID。返回是否成功。"""
    model_nb, definition = rustypot.find_model("sts3215")

    input(
        f"\n>>> 请把「{name}」电机接到控制板的 A 口或 B 口（任一口），"
        f"并确保另一个口空着，然后上电、按回车继续... "
    )

    # 上电后等待串口出现
    wait_for_port(port)

    bus = rustypot.Bus(port, BAUDRATE, 0.05, {})
    try:
        # 1) 扫描：总线上应该只有一个电机
        found = scan_single(bus, definition)
        if not found:
            print(f"  [失败] 未扫描到任何电机，请检查「{name}」是否已上电、接线是否牢固。")
            return False
        if len(found) > 1:
            print(f"  [警告] 总线上有多个电机 {found}，请只接「{name}」一个！")
            return False

        initial_id, found_model = next(iter(found.items()))
        if found_model != MODEL_NUMBER:
            print(f"  [失败] 电机模型号 {found_model} != 预期 {MODEL_NUMBER}（STS3215），接错电机？")
            return False

        # 2) 改 ID
        if initial_id == target_id:
            print(f"  [跳过] 电机已是目标 ID {target_id}，无需改动。")
            return True

        bus.change_id(definition, initial_id, target_id)
        # 改完后在目标 ID 下验证
        bus.set_baudrate(BAUDRATE)
        verify = bus.scan(definition, ids=[target_id])
        if verify and target_id in verify and verify[target_id] == MODEL_NUMBER:
            print(f"  [成功] '{name}': ID {initial_id} -> {target_id}")
            return True
        else:
            print(f"  [失败] 改 ID 后验证失败，scan({target_id}) = {verify}")
            return False
    except Exception as e:
        print(f"  [异常] {e!r}")
        return False
    finally:
        try:
            bus.close()
        except Exception:
            pass


def main() -> None:
    port = sys.argv[1] if len(sys.argv) > 1 else PORT_DEFAULT

    print("=" * 60)
    print("主臂 SO-101 舵机 ID 重刷（支持每次断电重连）")
    print(f"串口: {port}   波特率: {BAUDRATE}   模型: STS3215")
    print("=" * 60)
    print("刷写顺序（倒序，末端 -> 底座）:")
    for name, tid in MOTORS:
        print(f"  {tid} = {name}")
    print()
    print("操作要求：每刷一个电机，先断电，把该电机接到 A 口或 B 口（另一口空着），再上电，按回车。")
    print("控制板 USB 与舵机共电源，断电时串口会消失——这是正常现象，脚本会等它回来。")
    print()

    ok_count = 0
    for name, target_id in MOTORS:
        try:
            if setup_one(name, target_id, port):
                ok_count += 1
        except KeyboardInterrupt:
            print("\n用户中断。")
            break

    print()
    print("=" * 60)
    print(f"完成：成功 {ok_count}/{len(MOTORS)} 个电机。")
    if ok_count < len(MOTORS):
        print("失败的电机可重跑本脚本（已刷对的会自动跳过）。")
    print("=" * 60)


if __name__ == "__main__":
    main()
