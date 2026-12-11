#!/usr/bin/env python3
"""真机夹爪：量出实际活动范围，确认后把夹爪标定改成实际范围。

背景：夹爪标定范围既写进舵机的闭合/张开限位，又定义 0~100 刻度。
标定范围比夹爪实际范围高时，主臂捏紧后真机夹爪合不拢。

做法：
  1. 临时放开夹爪的限位（只动夹爪这一个舵机）
  2. 小步往下走，找到实际合拢的位置；停下，由你确认夹爪是否完全合拢
  3. 小步往上走，找到实际张开的最大位置；停下，由你确认
  4. 两个都确认后：备份并修改标定文件 lekiwi.json 里夹爪的 range，写回舵机限位，
     把旧的 gripper_map.json / gripper_scale.json 改名备份（刻度变了，必须重测）
     否则恢复原来的限位，不做任何修改

真机保持默认增益（不改 P）。夹爪会自己合拢、张开，请把手和异物离开夹爪。

用法：
    conda activate lekiwi_act
    python fix_gripper_range.py
"""

import json
import shutil
import time
from datetime import datetime
from pathlib import Path

from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

M = "arm_gripper"
PROBE_MIN, PROBE_MAX = 1024, 3800     # 探测时临时放开的限位
STEP = 16                             # 每步 16 个舵机步（约 1.4°）
STALL = 12                            # 位置落后目标超过 12 步视为顶住

robot = LeKiwi(LeKiwiConfig(
    port='/dev/serial/by-id/usb-1a86_USB_Single_Serial_5C93151033-if00',
    id='lekiwi', use_degrees=True, use_base=False,
))
robot.connect(calibrate=False)
bus = robot.bus


def raw(reg):
    return bus.read(reg, M, normalize=False)


def set_limits(lo, hi):
    """限位在 EEPROM 里，写之前要关夹爪扭矩。"""
    bus.disable_torque([M])
    bus.write("Min_Position_Limit", M, int(lo), normalize=False)
    bus.write("Max_Position_Limit", M, int(hi), normalize=False)
    bus.enable_torque([M])


def load():
    for reg in ("Present_Load", "Present_Current"):
        try:
            return bus.read(reg, M)
        except Exception:
            continue
    return None


calib_path = Path.home() / '.cache/huggingface/lerobot/calibration/robots/lekiwi/lekiwi.json'
file_cal = json.loads(calib_path.read_text())
file_min = file_cal[M]['range_min']
file_max = file_cal[M]['range_max']
orig_min = raw("Min_Position_Limit")
orig_max = raw("Max_Position_Limit")

print("=" * 60)
print("当前状态（舵机原始步数，4096 步 = 360°）")
print("=" * 60)
print(f"  标定文件 range      = [{file_min}, {file_max}]")
print(f"  舵机限位            = [{orig_min}, {orig_max}]")
print(f"  夹爪当前位置        = {raw('Present_Position')}")


def deg(steps):
    return steps * 360.0 / 4096.0


def probe(direction):
    """从当前位置按 direction(+1/-1) 小步走，返回顶住时的位置。"""
    goal = raw("Present_Position")
    extreme = goal
    stall = 0
    last_print = goal
    while True:
        nxt = goal + direction * STEP
        if nxt < PROBE_MIN or nxt > PROBE_MAX:
            break
        goal = nxt
        bus.write("Goal_Position", M, goal, normalize=False)
        time.sleep(0.4)
        p = raw("Present_Position")
        if (direction < 0 and p < extreme) or (direction > 0 and p > extreme):
            extreme = p
        if abs(last_print - p) >= 128:
            print(f"    位置 {p}   goal {goal}")
            last_print = p
        blocked = (direction < 0 and p > goal + STALL) or (direction > 0 and p < goal - STALL)
        if blocked:
            stall += 1
            if stall >= 2:
                break
        else:
            stall = 0
    return extreme, goal


try:
    set_limits(PROBE_MIN, PROBE_MAX)
except Exception:
    set_limits(orig_min, orig_max)
    raise

try:
    # ---------- 合拢端 ----------
    print()
    print("=" * 60)
    print("第 1 步：夹爪慢慢合拢，找到实际合拢位置")
    print("=" * 60)
    low, goal_low = probe(-1)
    print(f"  停在 {low}（目标 {goal_low}），比标定下限 {file_min} 低 {file_min - low} 步 = {deg(file_min - low):.1f}°")
    print(f"  此时负载/电流 {load()}")
    closed_ok = input(">>> 现在真机夹爪两指是否已经完全贴住合拢？(y/n)：").strip().lower() == "y"

    # ---------- 张开端 ----------
    print()
    print("=" * 60)
    print("第 2 步：夹爪慢慢张开，找到实际张开的最大位置")
    print("=" * 60)
    high, goal_high = probe(+1)
    print(f"  停在 {high}（目标 {goal_high}），比标定上限 {file_max} 低 {file_max - high} 步 = {deg(file_max - high):.1f}°")
    print(f"  此时负载/电流 {load()}")
    open_ok = input(">>> 现在是不是夹爪能张开的最大程度，没有被东西挡住？(y/n)：").strip().lower() == "y"
except (Exception, KeyboardInterrupt):
    # 中途出错或 Ctrl+C：恢复原来的限位，不做任何修改
    set_limits(orig_min, orig_max)
    try:
        robot.disconnect()
    except Exception:
        pass
    print("\n中途中断，已恢复原来的限位，未改任何文件。")
    raise

# ---------- 决定怎么改 ----------
new_min, new_max = file_min, file_max
notes = []
if closed_ok and low < file_min - 40:
    new_min = low + 8
    notes.append(f"range_min: {file_min} → {new_min}")
elif low < file_min - 40:
    notes.append(f"合拢端没有确认，range_min 不改（实测合拢位置 {low}）")
else:
    notes.append(f"合拢端和标定下限基本一致（实测 {low}），range_min 不改")

if open_ok and file_max - high > 40:
    new_max = high - 8
    notes.append(f"range_max: {file_max} → {new_max}")
elif file_max - high > 40:
    notes.append(f"张开端没有确认，range_max 不改（实测张开上限 {high}）")
else:
    notes.append(f"张开端和标定上限基本一致（实测 {high}），range_max 不改")

print()
print("=" * 60)
print("结论")
print("=" * 60)
print(f"  实际活动范围约 [{low}, {high}]，宽 {high - low} 步 = {deg(high - low):.1f}°")
print(f"  标定范围     [{file_min}, {file_max}]，宽 {file_max - file_min} 步 = {deg(file_max - file_min):.1f}°")
for n in notes:
    print("  - " + n)

runtime_dir = Path(__file__).parent
if (new_min, new_max) == (file_min, file_max):
    set_limits(orig_min, orig_max)
    bus.write("Goal_Position", M, min(max(raw("Present_Position"), orig_min + 40), orig_max - 40), normalize=False)
    print("  没有需要修改的地方，已恢复原来的限位，未改任何文件。")
else:
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    backup = calib_path.with_name(f"lekiwi.json.bak-{stamp}")
    shutil.copy2(calib_path, backup)
    file_cal[M]['range_min'] = int(new_min)
    file_cal[M]['range_max'] = int(new_max)
    calib_path.write_text(json.dumps(file_cal, indent=4))
    print(f"  ✅ 标定文件已修改，备份在: {backup}")

    set_limits(new_min, new_max)
    bus.write("Goal_Position", M, int(new_min + 0.3 * (new_max - new_min)), normalize=False)
    time.sleep(1.0)
    lo_now, hi_now = raw("Min_Position_Limit"), raw("Max_Position_Limit")
    print(f"  舵机限位现在是 [{lo_now}, {hi_now}]  {'✅ 写入成功' if (lo_now, hi_now) == (int(new_min), int(new_max)) else '❌ 和预期不一致，请把这一行发回来'}")

    for name in ("gripper_map.json", "gripper_scale.json"):
        p = runtime_dir / name
        if p.exists():
            p.rename(runtime_dir / f"{name}.bak")
            print(f"  旧映射已改名备份: {name} → {name}.bak")
    print()
    print("  刻度变了，接下来按顺序运行：")
    print("    python align_gripper.py        # 重新量夹爪两端")
    print("    python match_gripper_mid.py    # 重新核对中间点")
    print("    然后按它最后一行提示的参数启动 teleop_direct.py")

try:
    robot.disconnect()
except Exception:
    pass
print("完成。")
