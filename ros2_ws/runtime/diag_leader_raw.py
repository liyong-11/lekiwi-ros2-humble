"""Diagnose SO-101 leader arm: read raw Present_Position registers.

Reads the RAW position register values (normalize=False) so we can tell whether
the servos actually report live positions that change when you move the arm by hand,
or whether the read value is frozen (communication/calibration issue).

Usage:
    conda activate lekiwi_act
    python diag_leader_raw.py
"""

import time
from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

PORT = "/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00"
ID = "so101_leader1"

leader = SO101Leader(
    SO101LeaderConfig(
        port=PORT,
        id=ID,
        use_degrees=True,
    )
)
leader.connect(calibrate=False)
print("Connected to leader. Reading RAW Present_Position (normalize=False).")
print("Move the arm joints by hand, LARGE and CONTINUOUSLY, during the read.")
print()

try:
    for i in range(12):
        try:
            raw = leader.bus.sync_read("Present_Position", normalize=False)
            print(f"[{i:02d}] {raw}")
        except Exception as e:
            print(f"[{i:02d}] Read error: {e}")
        time.sleep(0.3)
finally:
    leader.disconnect()
    print()
    print("Done.")
