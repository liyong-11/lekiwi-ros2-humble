"""Role-aware device construction and serial lifetimes for runtime tools."""

import argparse
import json
from contextlib import ExitStack, contextmanager
from pathlib import Path

DEFAULT_CONFIG = Path(__file__).resolve().parents[1] / "config" / "runtime.json"
_UNSET = object()


def load_config(config_path):
    path = Path(config_path).expanduser().resolve()
    cfg = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(cfg, dict):
        raise ValueError("runtime.json must contain an object")
    if cfg.get("leader_port") and cfg.get("leader_port") == cfg.get("robot_port"):
        raise ValueError("leader_port and robot_port must refer to distinct devices")
    return cfg | {"_config_path": path}


def tool_parser(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--config", default=DEFAULT_CONFIG, type=Path, help="Path to runtime.json")
    parser.add_argument("--dry-run", action="store_true", help="Print the selected role and operation without opening hardware")
    return parser


def preview_tool(args, cfg, *roles):
    if not args.dry_run:
        return False
    for role in roles:
        print(f"{role} {cfg[f'{role}_id']} @ {cfg[f'{role}_port']}")
    print("[dry-run] 未打开串口，未写寄存器或文件。")
    return True


def make_leader(cfg):
    from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig

    return SO101Leader(SO101LeaderConfig(
        port=cfg["leader_port"], id=cfg["leader_id"], use_degrees=True,
    ))


def make_robot(cfg, *, teleop=False, max_step=_UNSET):
    from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig

    options = {}
    if teleop:
        options = {
            "arm_velocity_joints": cfg.get("arm_velocity_joints", ["arm_wrist_roll"]),
            "arm_velocity_kp": cfg.get("arm_velocity_kp", 5.0),
            "arm_velocity_max_deg_s": cfg.get("arm_velocity_max_deg_s", 80.0),
        }
    if max_step is _UNSET:
        max_step = cfg.get("max_relative_target_degrees", 10.0)
    return LeKiwi(LeKiwiConfig(
        port=cfg["robot_port"],
        id=cfg["robot_id"],
        cameras={},
        use_degrees=True,
        use_base=cfg.get("use_base", False) if teleop else False,
        max_relative_target=max_step,
        **options,
    ))


@contextmanager
def connected_bus(device, *, handshake=True, disable_torque=False):
    """Connect without SOLeader/LeKiwi auto-configuration or implicit writes."""
    with ExitStack() as stack:
        stack.callback(device.bus.disconnect, disable_torque=disable_torque)
        if handshake:
            device.bus.connect()
        else:
            device.bus.connect(handshake=False)
        yield device


@contextmanager
def connected_robot(robot):
    """Register shutdown before any portion of native connect can enable motors."""
    def disconnect_if_open():
        if robot.bus.is_connected:
            robot.disconnect()

    with ExitStack() as stack:
        stack.callback(disconnect_if_open)
        robot.connect(calibrate=False)
        yield robot


def config_path(cfg, key, default):
    """Resolve a tool output path using the same root as the teleop mapping."""
    value = cfg.get(key)
    if value is None:
        return Path(__file__).resolve().with_name(default)
    return (Path(cfg["_config_path"]).parent / Path(value).expanduser()).resolve()


def write_json(path, value):
    """Save a complete JSON document before replacing the active mapping."""
    from tempfile import NamedTemporaryFile

    with NamedTemporaryFile(mode="w", dir=path.parent, delete=False, encoding="utf-8") as temp:
        temporary_path = Path(temp.name)
        try:
            json.dump(value, temp, indent=4)
            temp.write("\n")
            temp.close()
            temporary_path.replace(path)
        finally:
            temporary_path.unlink(missing_ok=True)


def repair_calibration(role, description):
    """Preview or restore the selected role's saved calibration to EEPROM."""
    import os

    parser = tool_parser(description)
    parser.add_argument("--calibration", type=Path, help="Override the saved calibration JSON")
    args = parser.parse_args()
    cfg = load_config(args.config)
    cache = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache"))
    hub = Path(os.environ.get("HF_HOME", cache / "huggingface"))
    lerobot_home = Path(os.environ.get("HF_LEROBOT_HOME", hub / "lerobot"))
    base = Path(os.environ.get("HF_LEROBOT_CALIBRATION", lerobot_home / "calibration"))
    directory = "teleoperators/so_leader" if role == "leader" else "robots/lekiwi"
    path = (args.calibration or base / directory / f"{cfg[f'{role}_id']}.json").expanduser()
    print(f"标定文件 {path}")
    if preview_tool(args, cfg, role):
        if path.is_file():
            print(path.read_text(encoding="utf-8"))
        return

    from lerobot.motors import MotorCalibration

    file_calibration = json.loads(path.read_text(encoding="utf-8"))
    device = make_leader(cfg) if role == "leader" else make_robot(cfg)
    names = device.bus.motors if role == "leader" else device.arm_motors
    calibration = {name: MotorCalibration(**file_calibration[name]) for name in names}
    for name, value in calibration.items():
        if value.id != device.bus.motors[name].id or not 0 <= value.range_min < value.range_max <= 4095:
            raise ValueError(f"无效的标定 {name}: {value}")
    print(f"写入 {role} @ {cfg[f'{role}_port']}: {list(calibration)}")
    with connected_bus(device, disable_torque=True):
        bus = device.bus
        previous = bus.read_calibration()
        bus.disable_torque(num_retry=5)
        try:
            bus.write_calibration(calibration, cache=False)
            actual = bus.read_calibration()
            for name, expected in calibration.items():
                got = actual[name]
                if (got.homing_offset, got.range_min, got.range_max) != (
                    expected.homing_offset, expected.range_min, expected.range_max,
                ):
                    raise RuntimeError(f"{name} 写入后的标定验证失败")
        except BaseException:
            bus.write_calibration({name: previous[name] for name in names}, cache=False)
            raise
    print("EEPROM 标定写入并验证完成。")
