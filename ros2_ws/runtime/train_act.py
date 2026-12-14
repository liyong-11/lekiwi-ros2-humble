"""Launch native LeRobot ACT training against the selected local six-joint dataset."""

import argparse
import json
import os
from pathlib import Path
import runpy
import shlex
import sys


WORKSPACE = Path(__file__).resolve().parents[1]
PROJECT = WORKSPACE.parent
TRAINER = "lerobot.scripts.lerobot_train"


def _project_path(value):
    path = Path(value).expanduser()
    return (path if path.is_absolute() else PROJECT / path).resolve()


def _positive_integer(value, name):
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ValueError(f"{name} must be a positive integer")
    return value


def _text(value, name):
    if not isinstance(value, str) or not value.strip() or any(c in value for c in ("\n", "\r", "\0")):
        raise ValueError(f"{name} must be a nonempty single-line string")
    return value


def _path_component(value, name):
    value = _text(value, name)
    if "/" in value or value in (".", ".."):
        raise ValueError(f"{name} must be a single directory name")
    return value


def _checkpoint(path, dataset_root, repo_id):
    path = _project_path(path)
    if path.is_dir():
        path /= "train_config.json"
    checkpoint = json.loads(path.read_text())
    dataset = checkpoint.get("dataset") or {}
    if dataset.get("repo_id") != repo_id or not dataset.get("root") or _project_path(dataset["root"]) != dataset_root:
        raise ValueError("Training checkpoint belongs to a different dataset; select its matching runtime config")
    if (checkpoint.get("policy") or {}).get("type") != "act":
        raise ValueError("Training checkpoint must come from an ACT run")
    return path, checkpoint


def _command(cfg, args, passthrough):
    dataset_root = _project_path(_text(args.dataset_root or cfg["dataset_root"], "dataset_root"))
    repo_id = _text(args.repo_id or cfg["dataset_repo_id"], "dataset_repo_id")
    python = _text(os.environ.get("TASK_PYTHON") or cfg["task_python"], "task_python")
    reserved = {
        "--dataset", "--dataset.root", "--dataset.repo_id", "--dataset-root", "--dataset-repo-id",
        "--policy", "--policy.type", "--policy.path", "--resume", "--config_path",
        "--dataset.video_backend", "--policy.push_to_hub", "--save_checkpoint_to_hub",
        "--output-dir", "--output_dir", "--job-name", "--job_name", "--steps",
        "--batch-size", "--batch_size", "--device", "--policy.device",
    }
    if any(option.partition("=")[0] in reserved for option in passthrough):
        raise ValueError("Use the launcher dataset/resume arguments to train local ACT")
    options = [
        f"--dataset.repo_id={repo_id}", f"--dataset.root={dataset_root}",
        "--policy.type=act", "--policy.push_to_hub=false",
    ]
    output = _project_path(args.output_dir) if args.output_dir is not None else None
    job, steps, batch, device = args.job_name, args.steps, args.batch_size, args.device
    if args.resume:
        path, checkpoint = _checkpoint(args.resume, dataset_root, repo_id)
        saved_output = checkpoint.get("output_dir")
        if output is not None and output.exists() and (
            not saved_output or output != _project_path(saved_output) or not output.is_dir()
        ):
            raise ValueError(f"Resume output already exists and belongs to a different run: {output}")
        options.extend(("--resume=true", f"--config_path={path}"))
    else:
        person = _path_component(repo_id.rsplit("/", 1)[-1], "dataset_repo_id name")
        job = job if job is not None else cfg.get("train_job_name", "lekiwi_act")
        output = output or _project_path(cfg.get("training_output_root", "outputs")) / person / _path_component(
            job, "train_job_name"
        )
        steps = steps if steps is not None else cfg.get("train_steps", 100000)
        batch = batch if batch is not None else cfg.get("train_batch_size", 8)
        device = device if device is not None else cfg.get("train_device", "cuda")
        options.extend(("--dataset.video_backend=pyav", "--env_eval_freq=0"))
    if output is not None:
        options.append(f"--output_dir={output}")
    if job is not None:
        options.append(f"--job_name={_path_component(job, 'train_job_name')}")
    if steps is not None:
        options.append(f"--steps={_positive_integer(steps, 'steps')}")
    if batch is not None:
        options.append(f"--batch_size={_positive_integer(batch, 'batch_size')}")
    if device is not None:
        options.append(f"--policy.device={_text(device, 'train_device')}")
    return [python, "-m", TRAINER, *options, *passthrough], dataset_root


def _train(config, dataset_root, options, *, allow_legacy_untimed=False):
    # This entry runs under the selected training Python with the vendored
    # LeRobot available, so the dry-run path needs no training dependencies.
    from audit_alignment import audit_alignment
    from lekiwi_recording import arm_dataset_features, load_compatible_dataset_info
    from start_host import camera_configs

    cfg = json.loads(Path(config).read_text())
    info = load_compatible_dataset_info(Path(dataset_root), arm_dataset_features(camera_configs(cfg)), cfg["fps"])
    if info.total_episodes < 1 or info.total_frames < 1:
        raise ValueError("Training requires at least one saved episode")
    report = audit_alignment(dataset_root, info=info, allow_legacy_untimed=allow_legacy_untimed)
    if report["status"] == "legacy_untimed":
        print("WARNING: Training on a legacy dataset without verifiable source timing.", file=sys.stderr, flush=True)
    else:
        print(f"Verified source alignment for {report['frames']} frames in {report['episodes']} episodes.", flush=True)
    sys.argv = [TRAINER, *options]
    runpy.run_module(TRAINER, run_name="__main__", alter_sys=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--config", default=os.environ.get("RUNTIME_CONFIG", WORKSPACE / "config/runtime.json"))
    parser.add_argument(
        "--allow-legacy-untimed", action="store_true",
        help="Permit training on an existing six-joint dataset without source timing",
    )
    parser.add_argument("--dry-run", action="store_true", help="Print the training command without running it")
    parser.add_argument("--resume", metavar="TRAIN_CONFIG", help="Local ACT train_config.json or its directory")
    parser.add_argument("--dataset-root", "--dataset.root", dest="dataset_root")
    parser.add_argument("--dataset-repo-id", "--dataset.repo_id", dest="repo_id")
    parser.add_argument("--output-dir", "--output_dir", dest="output_dir")
    parser.add_argument("--job-name", "--job_name", dest="job_name")
    parser.add_argument("--steps", type=int)
    parser.add_argument("--batch-size", "--batch_size", dest="batch_size", type=int)
    parser.add_argument("--device", "--policy.device", dest="device")
    args, passthrough = parser.parse_known_args()
    if passthrough[:1] == ["--"]:
        passthrough.pop(0)
    try:
        config = Path(args.config).expanduser().resolve()
        cfg = json.loads(config.read_text())
        command, dataset_root = _command(cfg, args, passthrough)
        if args.dry_run:
            print(shlex.join(command))
            return
        vendor = PROJECT / "lerobot-lekiwi-act/src"
        env = os.environ.copy()
        env["PYTHONPATH"] = os.pathsep.join(
            str(entry) for entry in (vendor, env.get("PYTHONPATH")) if entry
        )
        entry = [
            command[0], __file__, "_train", str(config), str(dataset_root),
            str(int(args.allow_legacy_untimed)), *command[3:],
        ]
        os.chdir(PROJECT)
        os.execvpe(command[0], entry, env)
    except (OSError, ValueError, KeyError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    if sys.argv[1:2] == ["_train"]:
        try:
            _train(sys.argv[2], sys.argv[3], sys.argv[5:], allow_legacy_untimed=sys.argv[4] == "1")
        except (OSError, ValueError, KeyError, TypeError) as error:
            raise SystemExit(f"Training failed: {error}") from error
    else:
        main()
