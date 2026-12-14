#!/usr/bin/env bash
set -e
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
project_dir="$(cd -- "$workspace_dir/.." && pwd)"
config="${RUNTIME_CONFIG:-$workspace_dir/config/runtime.json}"
runtime_only=false
if [[ "${1:-}" == --runtime-only ]]; then
  runtime_only=true
  shift
fi
task_python="${TASK_PYTHON:-$(/usr/bin/python3 - "$config" <<'PY'
import json, sys
value = json.load(open(sys.argv[1])).get('task_python')
if not isinstance(value, str) or not value.strip():
    raise ValueError('runtime.json must specify task_python, or set TASK_PYTHON')
print(value)
PY
)}"
[[ -x "$task_python" ]] || { echo "LeRobot test Python is unavailable: $task_python" >&2; exit 1; }
test_dir="$workspace_dir/src/lekiwi_ros2_bridge/test"
ros_tests=(test_ros_integration.py test_launch_files.py)
runtime_ignores=()
ros_paths=()
for name in "${ros_tests[@]}"; do
  runtime_ignores+=("--ignore=$test_dir/$name")
  ros_paths+=("$test_dir/$name")
done
if [[ "$runtime_only" != true ]]; then
  source /opt/ros/humble/setup.bash
  source "$project_dir/.venvs/ros2/bin/activate"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-91}"
  export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-1}"
  PYTHONPATH="$workspace_dir/src/lekiwi_ros2_bridge:${PYTHONPATH:-}" \
    python -m pytest "${ros_paths[@]}" -q "$@"
fi
vendor_tests=()
for path in "$project_dir"/lerobot-lekiwi-act/tests/test_lekiwi*.py; do
  [[ -f "$path" ]] && vendor_tests+=("$path")
done
# Only the package test directory and native software tests are collected.
# runtime/test_wrist*.py and diagnostic/calibration tools operate real motors.
PYTHONDONTWRITEBYTECODE=1 PYNPUT_BACKEND=dummy \
  PYTHONPATH="$project_dir/lerobot-lekiwi-act/src:$workspace_dir/src/lekiwi_ros2_bridge:$workspace_dir/runtime" \
  "$task_python" -m pytest "$test_dir" "${vendor_tests[@]}" "${runtime_ignores[@]}" -q "$@"
