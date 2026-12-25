#!/usr/bin/env bash
# Read-only ROS1 web joint monitor launcher (inspired by g1_deploy/apps/monitor/monitor.sh)
# Usage: bash monitor/monitor.sh [HOST=0.0.0.0] [PORT=8765] [MODEL_TYPE=pi]
set -eo pipefail

if [[ -z "${ROS_DISTRO:-}" && -f /opt/ros/noetic/setup.bash ]]; then
    # shellcheck disable=SC1091
    source /opt/ros/noetic/setup.bash
fi
set -u

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
root_dir="$(cd -- "$script_dir/.." && pwd)"
config_file="$root_dir/src/hightorque_rl_inference/config_example.yaml"

host="${1:-0.0.0.0}"
port="${2:-8765}"
model_type="${3:-pi}"
python_bin="${PYTHON_BIN:-python3}"

exec "$python_bin" -u "$script_dir/joint_monitor.py" \
    --config "$config_file" \
    --model-type "$model_type" \
    --host "$host" \
    --port "$port" \
    --rate 50
