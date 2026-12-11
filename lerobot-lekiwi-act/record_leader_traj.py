#!/usr/bin/env python
"""纯主臂轨迹记录脚本（只连 SO-101 主臂，不碰真机/摄像头）。

用途：验证主臂 6 关节 + 夹爪能否被稳定读取，并把遥操作轨迹录成 CSV，
方便后续回放检查、或作为 ACT 采集前的连通性验证。

特点：
  - 只连主臂（/dev/ttyACM0），无需真机、无需 ROS、无需摄像头
  - 实时读取 6 关节角度（度）+ 夹爪开合（0-100）
  - 按「回车」开始录制，再按「回车」停止；Ctrl+C 退出并保存
  - 输出 CSV：时间戳 + 7 列（6 关节 + gripper）

用法：
    conda activate lekiwi_act
    python record_leader_traj.py --port /dev/ttyACM0 --fps 30 --out data/leader_traj.csv
"""

import argparse
import csv
import select
import sys
import time

from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]


def main():
    parser = argparse.ArgumentParser(description="纯主臂轨迹记录")
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--fps", type=int, default=30)
    parser.add_argument("--out", default="data/leader_traj.csv")
    args = parser.parse_args()

    # 连接主臂
    config = SO101LeaderConfig(port=args.port, id="so101_leader1")
    leader = SO101Leader(config)
    print(f"连接主臂 {args.port} ...")
    leader.connect()
    if not leader.is_connected:
        raise RuntimeError("主臂连接失败！请确认主臂已上电、/dev/ttyACM0 存在。")
    print("主臂已连接。")

    print()
    print("=" * 60)
    print("  [回车] 开始 / 停止录制")
    print("  [Ctrl+C] 退出并保存")
    print(f"  输出   : {args.out}")
    print(f"  帧率   : {args.fps} FPS")
    print("=" * 60)
    print("实时角度（度）：")
    print("  shoulder_pan | shoulder_lift | elbow_flex | wrist_flex | wrist_roll | gripper")
    print()

    period = 1.0 / args.fps
    recording = False
    frames = []
    frame_count = 0

    try:
        while True:
            t0 = time.perf_counter()

            # 读主臂动作
            action = leader.get_action()
            row = [round(action[f"{j}.pos"], 3) for j in JOINTS]

            # 实时打印
            line = "  " + " | ".join(f"{v:>12}" for v in row)
            tag = "●录制中" if recording else "○待机  "
            print(f"\r{tag} {line}", end="", flush=True)

            # 录制
            if recording:
                frames.append([time.time()] + row)
                frame_count += 1

            # 非阻塞检测回车键 → 切换录制状态
            if select.select([sys.stdin], [], [], 0)[0]:
                sys.stdin.readline()  # 消费回车
                recording = not recording
                if recording:
                    print("\n  ● 开始录制 ...")
                else:
                    print(f"\n  ○ 停止录制，本段共 {frame_count} 帧。")

            # 帧率控制
            elapsed = time.perf_counter() - t0
            time.sleep(max(0.0, period - elapsed))

    except KeyboardInterrupt:
        print("\n  收到 Ctrl+C，停止。")
    finally:
        # 写 CSV
        if frames:
            with open(args.out, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["timestamp"] + JOINTS)
                w.writerows(frames)
            print(f"已保存 {len(frames)} 帧到 {args.out}")
        else:
            print("没有录制任何帧。")

        leader.disconnect()


if __name__ == "__main__":
    main()
