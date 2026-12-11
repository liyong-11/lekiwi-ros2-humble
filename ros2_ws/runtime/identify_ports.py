#!/usr/bin/env python3
"""一次性探测：确认两个串口各自连的是主臂还是真机。

方法：分别连接每个串口，用 rustypot 的 scan() 扫描舵机 ID 1~12，
读出每个 ID 的型号和当前位置，从而判断：
    - 主臂 SO-101：6 个舵机（ID 1~6）
    - 真机 LeKiwi：6 个手臂舵机（ID 1~6）+ 3 个轮子（ID 7~9），共 9 个

用法：
    conda activate lekiwi_act
    python identify_ports.py
"""

import rustypot

PORTS = {
    "5C93151033": "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00",
    "5C94082806": "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C94082806-if00",
}


def probe(port: str):
    _, definition = rustypot.find_model("sts3215")

    print(f"\n{'='*60}")
    print(f"端口 {port}")
    print(f"{'='*60}")

    try:
        # Bus(port, baudrate, timeout, {id: definition})
        # STS3215 默认波特率 1_000_000；给一个覆盖 1~12 的定义字典
        defs = {i: definition for i in range(1, 13)}
        bus = rustypot.Bus(port, 1_000_000, 0.1, defs)
    except Exception as e:
        print(f"  ❌ 打开失败: {e}")
        return

    try:
        # scan() 扫描总线上的所有舵机，返回 (id, model) 列表或类似结构
        found = bus.scan(definition)
        print(f"  scan() 返回: {found!r}")
    except Exception as e:
        print(f"  scan() 报错: {e}")
        found = None

    # 无论 scan 是否成功，都尝试逐个读 ID 1~12 的型号 + 位置
    print("  逐个读 ID 1~12 ...")
    detected = []
    for i in range(1, 13):
        try:
            model = bus.read_register(i, "Model_Number")
            pos = bus.read_register(i, "Present_Position")
            detected.append(i)
            print(f"  ✅ ID={i:2d}  model={model}  pos={pos}")
        except Exception:
            pass

    n = len(detected)
    print(f"  共发现 {n} 个舵机: {detected}")
    if n >= 9:
        verdict = "真机 LeKiwi（9 个舵机：6 手臂 + 3 轮子）"
    elif 1 <= n <= 6:
        verdict = "主臂 SO-101（6 个舵机）"
    elif n == 0:
        verdict = "无响应（可能端口错/断电/被占用）"
    else:
        verdict = f"未知（{n} 个舵机）"
    print(f"  → 判断：{verdict}")

    try:
        bus.close()
    except Exception:
        pass


def main():
    for name, port in PORTS.items():
        probe(port)


if __name__ == "__main__":
    main()
