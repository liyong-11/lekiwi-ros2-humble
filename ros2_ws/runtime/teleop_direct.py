#!/usr/bin/env python3
"""LeKiwi 主臂 → 真机 直接遥操作桥接（纯 Python，不经过 ROS2）。

功能：读 SO-101 主臂关节角度，映射到真机 LeKiwi 的关节名，实时发送给真机跟随。

用法（在 lekiwi_act 环境、真实终端里）：
    conda activate lekiwi_act
    python teleop_direct.py --config /path/to/runtime.json

安全特性：
    - 内置 max_relative_target 钳制（单次动作相对当前真机位置的最大步进），
      防止方向/偏移配错时真机猛转。
    - 启动时要求真机已连接，并先读取真机当前位置。
    - Ctrl+C 或异常时立即停止真机（disable torque）。

需要你确认/调整的参数：
    - JOINT_MAP: 主臂关节名 -> 真机关节名
    - SIGN_MAP:  每个关节的方向（+1 同向，-1 反向），默认全 +1，需实测确认
    - OFFSET_MAP: 每个关节的固定角度偏移（度），默认 0，需实测确认
"""

import argparse
import json
import time
from pathlib import Path


# 主臂关节名 -> 真机关节名
JOINT_MAP = {
    "shoulder_pan": "arm_shoulder_pan",
    "shoulder_lift": "arm_shoulder_lift",
    "elbow_flex": "arm_elbow_flex",
    "wrist_flex": "arm_wrist_flex",
    "wrist_roll": "arm_wrist_roll",
    "gripper": "arm_gripper",
}

# 方向映射：+1 同向，-1 反向。先默认全 +1，实测后改。
SIGN_MAP = {
    "shoulder_pan": 1.0,
    "shoulder_lift": 1.0,
    "elbow_flex": 1.0,
    "wrist_flex": 1.0,
    "wrist_roll": 1.0,
    "gripper": 1.0,
}

# 固定角度偏移（度），先默认 0，实测后改。
OFFSET_MAP = {
    "shoulder_pan": 0.0,
    "shoulder_lift": 0.0,
    "elbow_flex": 0.0,
    "wrist_flex": 0.0,
    "wrist_roll": 0.0,
    "gripper": 0.0,
}

# 整圈关节（如 wrist_roll）：目标角度按圆周处理，范围始终在 [-180, 180)，跨接缝走短路。
# 默认为空（按普通关节线性处理），由 --wrap-joints 填入。需要先用 test_wrist_wrap.py 确认真机能跨接缝。
WRAP_JOINTS = set()
WRAP_ROBOT_KEYS = set()   # 由 WRAP_JOINTS 推出的真机键名，如 {"arm_wrist_roll.pos"}


def _wrap180(a):
    """把角度折算到 [-180, 180)。"""
    return (a + 180.0) % 360.0 - 180.0


# 真机跨接缝会绕远路的整圈关节（如 wrist_roll）：把接缝当成两端的挡块。
# 主臂读数按圆周连续累加（主臂跨接缝时不跳 360°），目标角度限制在 [-ENDSTOP, ENDSTOP]，
# 主臂超出跟得到的范围后真机停在端点，不会反向绕一圈。默认对 wrist_roll 生效，--no-endstop 关闭。
# 关节如果写在 WRAP_JOINTS 里，按整圈跟随处理，不按挡块处理。
ENDSTOP_JOINTS = {"wrist_roll"}
ENDSTOP = 179.9

# 速度模式关节（如 wrist_roll）：真机跨接缝会绕远路时，把真机这一关节换到速度模式，
# 由软件按圆周角度差给转速，永远沿短路转，整圈都能跟，朝向也和主臂一致。
# 目标角度折算到 [-180, 180)；--max-step 对它不生效，改由 VEL_MAX 限速。
# 默认对 wrist_roll 生效（test_wrist_vel.py 已在真机上验证），--vel-joints "" 关闭。
VEL_JOINTS = {"wrist_roll"}
VEL_ROBOT_KEYS = set()   # 由 VEL_JOINTS 推出的真机键名，如 {"arm_wrist_roll.pos"}
VEL_KP = 5.0             # 转速（度/秒）= VEL_KP × 角度差
VEL_MAX = 80.0           # 最高转速（度/秒）


# 比例系数：真机目标 = SIGN × SCALE × 主臂角度 + OFFSET，默认全 1。
# 夹爪用 align_gripper.py 量出的比例（--scale gripper_scale.json）。
SCALE_MAP = {
    "shoulder_pan": 1.0,
    "shoulder_lift": 1.0,
    "elbow_flex": 1.0,
    "wrist_flex": 1.0,
    "wrist_roll": 1.0,
    "gripper": 1.0,
}


def _interp(points, x):
    """按 [[主臂, 真机], ...]（主臂值递增）做分段线性插值，两端之外取端点值。"""
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    if x <= xs[0]:
        return ys[0]
    if x >= xs[-1]:
        return ys[-1]
    for i in range(len(xs) - 1):
        if xs[i] <= x <= xs[i + 1]:
            t = (x - xs[i]) / (xs[i + 1] - xs[i])
            return ys[i] + t * (ys[i + 1] - ys[i])
    return ys[-1]


def _map_action(leader_action, unwrap_state=None):
    """主臂动作 -> 真机动作：关节名映射 + 方向 + 比例 + 偏移（夹爪可用折线）。

    unwrap_state 是跨帧保存的字典（键为主臂关节名），记录挡块关节的主臂连续角度。
    """
    robot_action = {}
    for leader_key, robot_key in JOINT_MAP.items():
        leader_key_full = f"{leader_key}.pos"
        if leader_key_full not in leader_action:
            continue
        val = leader_action[leader_key_full]
        sign = SIGN_MAP.get(leader_key, 1.0)
        off = OFFSET_MAP.get(leader_key, 0.0)
        scale = SCALE_MAP.get(leader_key, 1.0)
        if leader_key == "gripper" and GRIPPER_POINTS:
            # 夹爪三点折线映射（--gripper-map），此时夹爪不用 SCALE/OFFSET
            target = _interp(GRIPPER_POINTS, sign * val)
        else:
            target = sign * scale * val + off
        if leader_key in WRAP_JOINTS or leader_key in VEL_JOINTS:
            target = _wrap180(target)
        elif leader_key in ENDSTOP_JOINTS:
            if unwrap_state is None:
                unwrap_state = {}
            prev = unwrap_state.get(leader_key, val)
            unwrap_state[leader_key] = prev + _wrap180(val - prev)
            target = max(-ENDSTOP, min(ENDSTOP, sign * scale * unwrap_state[leader_key] + off))
        robot_action[f"{robot_key}.pos"] = target
    return robot_action


def _clamp_step(robot_action, last_goal, max_step):
    """限制真机目标相对上一帧目标的最大步进，防止方向/偏移配错时猛转。

    整圈关节按圆周差值计算步进并沿短路走；其他关节按普通差值计算。
    """
    if not max_step or max_step <= 0 or last_goal is None:
        return robot_action
    out = dict(robot_action)
    for k, v in out.items():
        prev = last_goal.get(k)
        if prev is None:
            continue
        is_wrap = k in WRAP_ROBOT_KEYS
        delta = _wrap180(v - prev) if is_wrap else v - prev
        if abs(delta) > max_step:
            delta = max_step if delta > 0 else -max_step
            out[k] = _wrap180(prev + delta) if is_wrap else prev + delta
    return out


# 夹爪三点折线（None = 不用）。由 match_gripper_mid.py 生成，--gripper-map 加载。
GRIPPER_POINTS = None


def main():
    global GRIPPER_POINTS, WRAP_JOINTS, WRAP_ROBOT_KEYS, ENDSTOP_JOINTS, VEL_JOINTS, VEL_ROBOT_KEYS
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, help="Path to runtime.json")
    parser.add_argument("--rate", type=float, default=30.0, help="Control loop rate in Hz")
    parser.add_argument("--max-step", type=float, default=10.0,
                        help="Max per-step relative target (degrees). 0 or negative = unlimited.")
    parser.add_argument("--offset", type=str, default=None,
                        help="可选的 OFFSET_MAP，JSON 字符串或 json 文件路径，覆盖源码默认值。"
                             "如 '{\"shoulder_lift\": -120.0}'")
    parser.add_argument("--offset-extra", type=str, default=None,
                        help="可选的 JSON 字符串，在 --offset 之后再覆盖个别关节的偏移。"
                             "如 '{\"wrist_roll\": 0.0}' 表示手腕滚转不做零位偏移")
    parser.add_argument("--scale", type=str, default=None,
                        help="可选的 SCALE_MAP，JSON 文件路径或 JSON 字符串，覆盖源码默认值。"
                             "夹爪用 align_gripper.py 生成的 gripper_scale.json")
    parser.add_argument("--gripper-map", type=str, default=None,
                        help="可选的夹爪三点折线文件（match_gripper_mid.py 生成的 gripper_map.json）。"
                             "加载后夹爪改用折线映射，不再使用夹爪的 SCALE/OFFSET")
    parser.add_argument("--wrap-joints", type=str, default="",
                        help="按整圈方式跟随的主臂关节，逗号分隔，如 wrist_roll。"
                             "目标角度折算到 [-180, 180)，跨接缝时沿短路走。先用 test_wrist_wrap.py 确认真机支持")
    parser.add_argument("--no-endstop", action="store_true",
                        help="关闭挡块处理（wrist_roll 不用速度模式时，默认把它的接缝当成两端挡块）")
    parser.add_argument("--vel-joints", type=str, default="wrist_roll",
                        help="用速度模式整圈跟随的主臂关节，逗号分隔，默认 wrist_roll；给空字符串关闭")
    parser.add_argument("--vel-kp", type=float, default=VEL_KP,
                        help="速度模式关节的转速系数：转速（度/秒）= 系数 × 角度差，默认 %(default)s")
    parser.add_argument("--vel-max", type=float, default=VEL_MAX,
                        help="速度模式关节的最高转速（度/秒），默认 %(default)s（真机上只验证到这个值）")
    args = parser.parse_args()

    cfg = json.loads(Path(args.config).read_text())

    # 支持从命令行覆盖 OFFSET_MAP（零位对齐后的偏移）
    if args.offset:
        if Path(args.offset).exists():
            extra = json.loads(Path(args.offset).read_text())
        else:
            extra = json.loads(args.offset)
        OFFSET_MAP.update(extra)
        print("已加载偏移覆盖：", extra, flush=True)
    if args.offset_extra:
        extra2 = json.loads(args.offset_extra)
        OFFSET_MAP.update(extra2)
        print("已加载偏移二次覆盖：", extra2, flush=True)
    if args.scale:
        if Path(args.scale).exists():
            extra_scale = json.loads(Path(args.scale).read_text())
        else:
            extra_scale = json.loads(args.scale)
        SCALE_MAP.update(extra_scale)
        print("已加载比例覆盖：", extra_scale, flush=True)
    if args.gripper_map:
        GRIPPER_POINTS = json.loads(Path(args.gripper_map).read_text())["points"]
        print("已加载夹爪折线映射：", GRIPPER_POINTS, flush=True)
    if args.wrap_joints:
        names = [s.strip() for s in args.wrap_joints.split(",") if s.strip()]
        unknown = [s for s in names if s not in JOINT_MAP]
        if unknown:
            raise SystemExit(f"--wrap-joints 里有未知关节：{unknown}，可选：{list(JOINT_MAP)}")
        WRAP_JOINTS = set(names)
        WRAP_ROBOT_KEYS = {f"{JOINT_MAP[s]}.pos" for s in names}
        print("整圈跟随关节：", names, flush=True)
    names = [s.strip() for s in args.vel_joints.split(",") if s.strip()]
    unknown = [s for s in names if s not in JOINT_MAP]
    if unknown:
        raise SystemExit(f"--vel-joints 里有未知关节：{unknown}，可选：{list(JOINT_MAP)}")
    if set(names) & WRAP_JOINTS:
        raise SystemExit("同一个关节不能同时写在 --vel-joints 和 --wrap-joints 里")
    VEL_JOINTS = set(names)
    VEL_ROBOT_KEYS = {f"{JOINT_MAP[s]}.pos" for s in names}
    if VEL_JOINTS:
        ENDSTOP_JOINTS = ENDSTOP_JOINTS - VEL_JOINTS
        print("速度模式整圈跟随关节：", names,
              f"（最高 {args.vel_max:.0f}°/秒，沿短路转）", flush=True)
    if args.no_endstop:
        ENDSTOP_JOINTS = set()
    elif ENDSTOP_JOINTS:
        print("挡块处理关节：", sorted(ENDSTOP_JOINTS),
              f"（目标限制在 ±{ENDSTOP}°，真机不越过接缝）", flush=True)

    # 延迟导入，避免无 lerobot 环境下 import 失败。
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
    from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

    # ---- 连接真机（follower）----
    print(f"连接真机 @ {cfg['robot_port']} ...", flush=True)
    robot = LeKiwi(
        LeKiwiConfig(
            port=cfg["robot_port"],
            id=cfg["robot_id"],
            cameras={},          # 不接摄像头，纯关节跟随
            use_degrees=True,
            max_relative_target=None,  # 我们自己在下面做钳制，避免依赖 config
            use_base=cfg.get("use_base", False),
        )
    )
    robot.connect(calibrate=False)   # 不重新标定，用已有标定文件
    print("真机已连接。", flush=True)

    # ---- 连接主臂（leader）----
    print(f"连接主臂 @ {cfg['leader_port']} ...", flush=True)
    leader = SO101Leader(
        SO101LeaderConfig(
            port=cfg["leader_port"],
            id=cfg["leader_id"],
            use_degrees=True,
        )
    )
    leader.connect(calibrate=False)
    if not leader.is_calibrated:
        robot.disconnect()
        leader.disconnect()
        raise SystemExit("主臂标定缺失或不匹配，请先标定主臂。")

    # 关键：STS3215 扭矩关闭时不刷新 Present_Position，导致主臂读数冻结。
    # 解决：开扭矩 + 把 P/I/D 增益降为 0，使舵机既能刷新位置、又完全不抵抗手动掰动。
    # （已验证：P=0 时主臂完全松、位置正常更新；P=2 仍有轻微阻力会"吸住"。）
    LOW_GAIN_P = 0
    LOW_GAIN_I = 0
    LOW_GAIN_D = 0
    leader_names = ["shoulder_pan", "shoulder_lift", "elbow_flex",
                    "wrist_flex", "wrist_roll", "gripper"]
    for n in leader_names:
        leader.bus.write("P_Coefficient", n, LOW_GAIN_P)
        leader.bus.write("I_Coefficient", n, LOW_GAIN_I)
        leader.bus.write("D_Coefficient", n, LOW_GAIN_D)
    leader.enable_torque()
    print(f"主臂已连接，已设低增益(P={LOW_GAIN_P})并开启扭矩。开始遥操作跟随，Ctrl+C 停止。", flush=True)

    # ---- 速度模式关节：真机换到速度模式（切模式必须先关扭矩）----
    vel_names = [JOINT_MAP[j] for j in sorted(VEL_JOINTS)]

    def vel_write(speeds):
        """给速度模式关节下转速（度/秒），{"arm_wrist_roll": 50.0}。"""
        if speeds:
            robot.bus.sync_write(
                "Goal_Velocity", {n: LeKiwi._degps_to_raw(float(v)) for n, v in speeds.items()}, normalize=False)

    def vel_stop():
        try:
            vel_write(dict.fromkeys(vel_names, 0.0))
        except Exception as e:
            print(f"[warning] 速度模式关节停不下来: {e}", flush=True)

    def vel_restore_position_mode():
        if not vel_names:
            return
        vel_stop()
        try:
            robot.bus.disable_torque(vel_names)
            robot.bus.set_operating_mode("position", vel_names)
            robot.bus.enable_torque(vel_names)
        except Exception as e:
            print(f"[warning] 速度模式关节切回位置模式失败: {e}", flush=True)

    if vel_names:
        try:
            robot.bus.disable_torque(vel_names)
            robot.bus.set_operating_mode("velocity", vel_names)
            robot.bus.enable_torque(vel_names)
            vel_stop()
        except Exception:
            vel_restore_position_mode()
            raise
        time.sleep(0.3)
        print(f"真机 {vel_names} 已切到速度模式。", flush=True)

    period = 1.0 / args.rate
    # 记录真机当前实际位置，用于相对钳制。
    # 关键：先读真机当前位置作为 last_goal 基准，这样第一帧也会被钳制，
    # 避免主臂/真机零位不一致时真机瞬间跳到一个很远的绝对位置。
    try:
        present = robot.bus.sync_read("Present_Position", robot.arm_motors)
        last_goal = {f"{k}.pos": v for k, v in present.items()}
        print("真机当前基准位置已记录：", {k: round(v, 1) for k, v in last_goal.items()}, flush=True)
    except Exception as e:
        print(f"[warning] 无法读取真机基准位置，禁用首帧钳制: {e}", flush=True)
        last_goal = None

    print("实时状态（每 0.5s 刷新）：主臂角度 -> 真机目标角度", flush=True)
    last_print = 0.0
    unwrap_state = {}   # 挡块关节的主臂连续角度（跨接缝不跳变）
    vel_info = {}       # 速度模式关节最近一帧的（目标, 实际, 转速），只用于打印
    try:
        # 手腕这类整圈关节：启动时真机和主臂差得多的话，真机会转过去，先提醒。
        for j in sorted(ENDSTOP_JOINTS | VEL_JOINTS):
            k = f"{JOINT_MAP[j]}.pos"
            if last_goal is None or k not in last_goal:
                continue
            try:
                target0 = _map_action(leader.get_action()).get(k)
            except Exception as e:
                print(f"[warning] 启动前读主臂失败，跳过 {j} 的起始位置检查: {e}", flush=True)
                continue
            if target0 is None:
                continue
            if j in VEL_JOINTS:
                gap = _wrap180(target0 - last_goal[k])
                how = f"启动后真机会沿最短路径转过去，最高 {args.vel_max:.0f}°/秒"
            else:
                gap = target0 - last_goal[k]
                how = f"启动后真机会按每帧不超过 {args.max_step}° 的速度转过去，可能要转接近一圈"
            if abs(gap) > 30:
                print(f"[提醒] {j}：真机现在在 {last_goal[k]:.0f}°，主臂对应的目标是 {target0:.0f}°，相差 {gap:+.0f}°。{how}。",
                      flush=True)
                input(">>> 确认真机手腕周围没有障碍后按回车继续（Ctrl+C 取消）...")

        while True:
            t0 = time.perf_counter()

            # 1. 读主臂动作
            try:
                leader_action = leader.get_action()  # {"shoulder_pan.pos": 角度, ...}
            except Exception as e:
                print(f"[leader read error] {e}", flush=True)
                vel_stop()
                time.sleep(0.05)
                continue

            # 2. 映射关节名 + 方向 + 比例 + 偏移
            robot_action = _map_action(leader_action, unwrap_state)
            # 速度模式关节不走 Goal_Position，单独拿出来
            vel_targets = {k: robot_action.pop(k) for k in VEL_ROBOT_KEYS if k in robot_action}

            # 3. 相对步进钳制（防止方向/偏移配错时猛转）
            robot_action = _clamp_step(robot_action, last_goal, args.max_step)

            # 4. 发送给真机
            try:
                if robot_action:
                    sent = robot.send_action(robot_action)
                    # send_action 返回实际发送值，用它更新 last_goal
                    last_goal = {k: v for k, v in sent.items() if k.endswith(".pos")}
            except Exception as e:
                print(f"[robot send error] {e}", flush=True)
                vel_stop()
                time.sleep(0.05)
                continue

            # 4b. 速度模式关节：按圆周角度差给转速，永远沿短路转
            for k, tgt in vel_targets.items():
                name = k.removesuffix(".pos")
                try:
                    p = float(robot.bus.sync_read("Present_Position", [name])[name])
                    v = max(-args.vel_max, min(args.vel_max, args.vel_kp * _wrap180(tgt - p)))
                    vel_write({name: v})
                    vel_info[name] = (tgt, p, v)
                except Exception as e:
                    print(f"[velocity error] {name}: {e}", flush=True)
                    vel_stop()
                    time.sleep(0.05)
                    break

            # 5. 实时打印（0.5s 一次），方便判断方向/零位
            now = time.perf_counter()
            if now - last_print >= 0.5:
                last_print = now
                lead = {k.replace(".pos", ""): round(v, 1) for k, v in leader_action.items() if k.endswith(".pos")}
                goal = {k.replace(".pos", ""): round(v, 1) for k, v in robot_action.items() if k.endswith(".pos")}
                for k, v in vel_targets.items():
                    goal[k.replace(".pos", "")] = round(v, 1)
                line = f"  leader={lead}\n  goal  ={goal}"
                if vel_info:
                    line += "\n  速度模式关节（目标, 实际, 转速）=" + \
                            ", ".join(f"{k}: ({t:.1f}, {p:.1f}, {v:.0f}°/s)" for k, (t, p, v) in vel_info.items())
                print(line, flush=True)

            dt = time.perf_counter() - t0
            if dt < period:
                time.sleep(period - dt)

    except KeyboardInterrupt:
        print("\n停止遥操作，正在断开...", flush=True)
    finally:
        # 先让速度模式关节停下并切回位置模式，再断开
        vel_restore_position_mode()
        try:
            robot.disconnect()
        except Exception as e:
            print(f"robot disconnect error: {e}", flush=True)
        try:
            leader.disconnect()
        except Exception as e:
            print(f"leader disconnect error: {e}", flush=True)
        print("已断开。", flush=True)


if __name__ == "__main__":
    main()
