#!/usr/bin/env bash
set -euo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
exec "${TRAIN_LAUNCHER_PYTHON:-python3}" "$workspace_dir/runtime/train_act.py" "$@"
