"""Explicit real-hardware host entry point using the vendored LeKiwi host."""

import argparse
import inspect
import json
import logging
import math
from pathlib import Path
import signal


def camera_configs(cfg):
    """Share the host's effective image sizes and camera settings with clients."""
    from lerobot.cameras import Cv2Rotation
    from lerobot.cameras.opencv import OpenCVCameraConfig

    rotations = {
        0: Cv2Rotation.NO_ROTATION,
        90: Cv2Rotation.ROTATE_90,
        180: Cv2Rotation.ROTATE_180,
        270: Cv2Rotation.ROTATE_270,
    }
    return {
        name: OpenCVCameraConfig(
            index_or_path=cfg[name + "_camera"],
            fps=cfg["fps"],
            width=640 if name == "front" else 480,
            height=480 if name == "front" else 640,
            fourcc="YUYV",
            rotation=rotations[cfg[name + "_rotation"]],
            warmup_s=3,
        )
        for name in ("front", "wrist")
    }


def host_config(cfg):
    from lerobot.robots.lekiwi.config_lekiwi import LeKiwiHostConfig

    settings = {
        "host_duration_s": cfg["host_duration_s"],
        "control_hz": cfg.get("control_hz", 60),
        "observation_hz": cfg.get("observation_hz", cfg["fps"]),
        "observation_timeout_s": cfg.get("observation_timeout_s", 0.5),
        "command_timeout_s": cfg.get("command_timeout_s", 0.3),
    }
    for key, value in settings.items():
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{key} must be finite and positive")
    return LeKiwiHostConfig(
        connection_time_s=settings["host_duration_s"],
        max_loop_freq_hz=settings["control_hz"],
        observation_hz=settings["observation_hz"],
        observation_timeout_s=settings["observation_timeout_s"],
        watchdog_timeout_ms=settings["command_timeout_s"] * 1000,
    )


def main():
    logging.basicConfig(level=logging.INFO)
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    args = parser.parse_args()
    cfg = json.loads(Path(args.config).read_text())
    if not Path(cfg["robot_port"]).exists():
        raise SystemExit("Configure the actual robot_port in runtime.json; no device was opened.")
    from lerobot.robots.lekiwi import LeKiwi, LeKiwiConfig
    from lerobot.robots.lekiwi.lekiwi_host import LeKiwiServerConfig, main as run_host

    host = host_config(cfg)
    robot_config = LeKiwiConfig(
        port=cfg["robot_port"],
        id=cfg["robot_id"],
        cameras=camera_configs(cfg),
        use_degrees=True,
        max_relative_target=cfg["max_relative_target_degrees"],
        use_base=cfg.get("use_base", True),
        arm_velocity_joints=cfg.get("arm_velocity_joints", []),
        arm_velocity_kp=cfg.get("arm_velocity_kp", 5.0),
        arm_velocity_max_deg_s=cfg.get("arm_velocity_max_deg_s", 80.0),
    )
    robot = LeKiwi(robot_config)
    if set(robot.bus.calibration) != set(robot.bus.motors):
        raise SystemExit("Robot calibration is incomplete. Calibrate before starting the host.")

    def shutdown(_signum, _frame):
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        raise KeyboardInterrupt

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    inspect.unwrap(run_host)(
        LeKiwiServerConfig(robot=robot_config, host=host, allow_calibration_prompt=False)
    )


if __name__ == "__main__":
    main()
