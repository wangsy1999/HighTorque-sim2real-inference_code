#!/usr/bin/env bash
# Zero-ROS resident base service:
#   - hightorque_robot_base (Power BMS can0 + OLED /dev/ttyS4 + Yesense IMU /dev/ttyS7 + auto-yielding state_reader)
#   - monitor/joint_monitor.py (read-only web joint & IMU monitor on :8765 via local UDP :19870)
set -euo pipefail

root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
base_bin="$root_dir/build/src/hightorque_rl_inference/hightorque_robot_base"
config_file="$root_dir/src/hightorque_rl_inference/config_example.yaml"
robot_param="$root_dir/src/hightorque_rl_inference/config/12dof_STM32H730_pi_lubancat_params.yaml"

if [[ ! -x "$base_bin" ]]; then
    echo "Binary not found: $base_bin (run: bash scripts/build.sh)" >&2
    exit 1
fi

monitor_pid=""
cleanup() {
    if [[ -n "$monitor_pid" ]] && kill -0 "$monitor_pid" 2>/dev/null; then
        kill "$monitor_pid" 2>/dev/null || true
        wait "$monitor_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

python3 -u "$root_dir/monitor/joint_monitor.py" \
    --config "$config_file" \
    --host 0.0.0.0 \
    --port 8765 \
    --udp-port 19870 \
    --rate 50 &
monitor_pid=$!

"$base_bin" \
    --config "$config_file" \
    --robot-param "$robot_param" \
    "$@"
