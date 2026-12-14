"""Python 3.12+ worker for ROS-owned LeKiwi recording and ACT rollout."""

import argparse
from contextlib import ExitStack
from functools import partial
import math
from pathlib import Path
import signal


PROJECT_ROOT = Path(__file__).resolve().parents[2]


def project_path(value):
    path = Path(value).expanduser()
    return path if path.is_absolute() else PROJECT_ROOT / path


def client_config(cfg, command_port, observation_port, cameras, *, polling_timeout_ms=0):
    from lerobot.robots.lekiwi import LeKiwiClientConfig

    return LeKiwiClientConfig(
        remote_ip="127.0.0.1",
        id=cfg["robot_id"],
        port_zmq_cmd=command_port,
        port_zmq_observations=observation_port,
        arm_only=True,
        cameras=cameras,
        polling_timeout_ms=polling_timeout_ms,
        observation_timeout_s=cfg.get("observation_timeout_s", 0.5),
        command_timeout_s=cfg.get("command_timeout_s", 0.3),
        keyboard_invert_strafe=cfg.get("keyboard_invert_strafe", False),
    )


def record(cfg, command_port, observation_port):
    from lekiwi_recording import (
        RecordControls,
        arm_dataset_features,
        load_compatible_dataset_info,
        open_record_dataset,
        record_episodes,
        record_loop,
        validate_record_rates,
    )

    from audit_alignment import audit_alignment
    from recording_timing import AlignmentLimits, timing_features

    fps = cfg["fps"]
    control_hz = cfg.get("control_hz", 60)
    validate_record_rates(fps, control_hz)
    alignment = AlignmentLimits.from_config(cfg)
    total = cfg["episodes"]
    if isinstance(total, bool) or not isinstance(total, int) or total <= 0:
        raise ValueError("episodes must be a positive integer")
    for key in ("episode_time_s", "reset_time_s"):
        value = cfg[key]
        if (isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
                or value < 0 or (key == "episode_time_s" and value == 0)):
            raise ValueError(f"Invalid {key} for recording")
    task = cfg["task"]
    if not isinstance(task, str) or not task.strip() or task.startswith("请修改"):
        raise ValueError("Set a meaningful task description in runtime.json before recording")
    root = project_path(cfg["dataset_root"])
    resume = cfg.get("resume_recording", False)
    if not isinstance(resume, bool):
        raise ValueError("resume_recording must be true or false")
    if root.exists() and not resume:
        raise ValueError("Dataset already exists; set resume_recording=true or choose a new dataset_root")
    if resume and not (root / "meta/info.json").is_file():
        raise ValueError("resume_recording=true requires an existing local dataset with meta/info.json")

    from start_host import camera_configs

    cameras = camera_configs(cfg)
    features = arm_dataset_features(cameras) | timing_features(alignment)
    if resume:
        info = load_compatible_dataset_info(root, features, fps)
        if info.total_episodes >= total:
            audit_alignment(root, info=info, allow_empty=True)
            print(f"Dataset already meets the configured cap of {total} episodes: {root}", flush=True)
            return

    from arm_mapping import ArmMapping
    from arm_policy import attach_keyboard_base
    from hardware_tools import make_leader
    from leader_setup import connected_leader
    from lerobot.robots.lekiwi import LeKiwiClient
    from lerobot.utils.keyboard_input import create_key_listener

    mapping = ArmMapping.from_config(cfg)
    controls = RecordControls()
    with ExitStack() as stack:
        if resume:
            dataset = open_record_dataset(
                root=root, repo_id=cfg["dataset_repo_id"], fps=fps, features=features,
                robot_type=None, resume=True,
            )
            stack.callback(dataset.finalize)
        for sig in (signal.SIGINT, signal.SIGTERM):
            previous = signal.signal(sig, controls.stop)
            stack.callback(signal.signal, sig, previous)
        listener = create_key_listener(controls.key, controls_help="N/right next, R/left redo, Q/Esc save and quit")
        if listener is not None:
            stack.callback(listener.stop)
        if controls.stop_requested:
            return

        robot = LeKiwiClient(client_config(cfg, command_port, observation_port, cameras))
        stack.callback(lambda: robot.disconnect() if robot.is_connected else None)
        robot.connect()
        if controls.stop_requested:
            return
        attach_keyboard_base(stack, robot, controls.interrupted)
        if controls.stop_requested:
            return

        leader = make_leader(cfg)
        stack.enter_context(connected_leader(leader, cfg))
        if controls.stop_requested:
            return

        if not resume:
            dataset = open_record_dataset(
                root=root, repo_id=cfg["dataset_repo_id"], fps=fps, features=features,
                robot_type=robot.name, resume=False,
            )
            stack.callback(dataset.finalize)
        capture = partial(
            record_loop, robot=robot, leader=leader, mapping=mapping, controls=controls,
            fps=fps, control_hz=control_hz, single_task=task, alignment=alignment,
        )
        print(f"Recording six arm positions at {fps} FPS ({control_hz:g} Hz control) into {root}", flush=True)
        record_episodes(
            dataset, controls, capture, total=total,
            episode_time_s=cfg["episode_time_s"], reset_time_s=cfg["reset_time_s"],
        )
    print(f"Dataset finalized locally at {root}", flush=True)


def policy(cfg, command_port, observation_port):
    from arm_mapping import ARM_POSITION_KEYS
    from arm_policy import run_policy_with_keyboard
    from policy_validation import validate_policy_cameras, validate_policy_state_action
    from start_host import camera_configs

    from lerobot.configs import PreTrainedConfig
    from lerobot.inference import SyncInferenceConfig
    from lerobot.rollout import BaseStrategyConfig, RolloutConfig, build_rollout_context
    from lerobot.rollout.strategies import BaseStrategy
    from lerobot.utils.process import ProcessSignalHandler

    if not cfg.get("policy_path"):
        raise ValueError("Set policy_path to a local pretrained_model directory")
    path = project_path(cfg["policy_path"])
    if not (path / "config.json").is_file():
        raise ValueError("policy_path must be a local pretrained_model directory with config.json")
    policy_config = PreTrainedConfig.from_pretrained(path)
    if policy_config.type != "act":
        raise ValueError("This runtime supports ACT deployment only")
    cameras = camera_configs(cfg)
    validate_policy_state_action(policy_config)
    validate_policy_cameras(policy_config, cameras)
    policy_config.pretrained_path = path
    policy_config.device = cfg["policy_device"]
    return_to_initial = cfg.get("policy_return_to_initial_position", False)
    if not isinstance(return_to_initial, bool):
        raise ValueError("policy_return_to_initial_position must be true or false")
    velocity_joints = cfg.get("arm_velocity_joints", ())
    if not isinstance(velocity_joints, (list, tuple)):
        raise ValueError("arm_velocity_joints must name the continuous degree-controlled joints")
    circular_keys = frozenset(f"{joint}.pos" for joint in velocity_joints)
    if not circular_keys <= set(ARM_POSITION_KEYS):
        raise ValueError("arm_velocity_joints contains an unknown arm joint")
    config = RolloutConfig(
        robot=client_config(cfg, command_port, observation_port, cameras, polling_timeout_ms=10),
        policy=policy_config,
        strategy=BaseStrategyConfig(),
        inference=SyncInferenceConfig(),
        fps=cfg["fps"],
        task=cfg["task"],
        duration=cfg["policy_duration_s"],
        return_to_initial_position=return_to_initial,
    )
    signals = ProcessSignalHandler(use_threads=True)
    context = build_rollout_context(config, signals.shutdown_event)
    context.hardware.circular_position_keys = circular_keys
    run_policy_with_keyboard(context, BaseStrategy(config.strategy), signals.shutdown_event)


def main():
    from hardware_tools import load_config

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=["record", "policy"], required=True)
    parser.add_argument("--config", required=True)
    parser.add_argument("--command-port", type=int, required=True)
    parser.add_argument("--observation-port", type=int, required=True)
    args = parser.parse_args()
    cfg = load_config(args.config)
    runner = record if args.mode == "record" else policy
    runner(cfg, args.command_port, args.observation_port)


if __name__ == "__main__":
    main()
