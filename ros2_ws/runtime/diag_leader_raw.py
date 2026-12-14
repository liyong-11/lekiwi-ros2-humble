"""Diagnose SO-101 leader arm: read raw Present_Position registers.

Reads the RAW position register values (normalize=False) so we can tell whether
the servos actually report live positions that change when you move the arm by hand,
or whether the read value is frozen (communication/calibration issue).

Usage:
    conda activate lekiwi_act
    python diag_leader_raw.py
"""

import time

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
        stack.enter_context(connected_bus(leader, handshake=False))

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
            print()
            print("Done.")


if __name__ == "__main__":
    main()
