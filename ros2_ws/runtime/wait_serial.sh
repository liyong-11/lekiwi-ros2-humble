#!/usr/bin/env bash
# 等待 /dev/ttyACM* 设备节点出现，最多等 30 秒
for i in $(seq 1 30); do
    if ls /dev/ttyACM* >/dev/null 2>&1; then
        echo "=== 设备节点已出现 ==="
        ls -l /dev/ttyACM*
        echo "=== by-id 映射 ==="
        ls -l /dev/serial/by-id/ 2>/dev/null || echo "(by-id 尚未生成，可能还需 1-2 秒)"
        echo "=== 串号映射 ==="
        for dev in /sys/bus/usb/devices/*/; do
            if [ -f "$dev/idVendor" ] && grep -q "1a86" "$dev/idVendor" 2>/dev/null; then
                ser=$(cat "$dev/serial" 2>/dev/null)
                tty=$(ls "$dev"*/tty/ 2>/dev/null | head -1 | xargs basename 2>/dev/null)
                echo "serial=$ser -> tty=$tty"
            fi
        done
        exit 0
    fi
    sleep 1
done
echo "30 秒内未检测到设备节点，请重新插拔 USB 后再次运行本脚本"
exit 1
