#!/usr/bin/env python3
"""将配置指定的主臂标定文件写回主臂 EEPROM。"""

from hardware_tools import repair_calibration


if __name__ == "__main__":
    repair_calibration("leader", __doc__)
