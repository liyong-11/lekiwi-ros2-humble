#!/usr/bin/env python3
"""将配置指定的真机手臂标定值写回真机 EEPROM。"""

from hardware_tools import repair_calibration


if __name__ == "__main__":
    repair_calibration("robot", __doc__)
