#!/usr/bin/env bash
# Zero-ROS RL inference launcher (default: dry-run mode)
set -euo pipefail

root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
bin="$root_dir/build/src/hightorque_rl_inference/hightorque_rl_inference"
config_file="$root_dir/src/hightorque_rl_inference/config_example.yaml"
robot_param="$root_dir/src/hightorque_rl_inference/config/12dof_STM32H730_pi_lubancat_params.yaml"
policy_dir="$root_dir/src/hightorque_rl_inference/policy"

if [[ ! -x "$bin" ]]; then
    echo "Binary not found: $bin (run: bash scripts/build.sh)" >&2
    exit 1
fi

exec "$bin" \
    --config "$config_file" \
    --robot-param "$robot_param" \
    --policy-dir "$policy_dir" \
    "$@"
