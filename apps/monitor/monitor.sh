#!/usr/bin/env bash
# Copyright (c) 2026 Siyuan Wang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE
# Zero-ROS read-only web joint monitor launcher (reads UDP port & joint config from pi_locomotion.json)
# Usage: bash apps/monitor/monitor.sh [HOST=0.0.0.0] [PORT=8765] [UDP_PORT]
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
root_dir="$(cd -- "$script_dir/../.." && pwd)"
config_file="$root_dir/apps/locomotion/config/pi_locomotion.json"

host="${1:-0.0.0.0}"
port="${2:-8765}"
python_bin="${PYTHON_BIN:-python3}"

extra_args=()
if [[ -n "${3:-}" ]]; then
    extra_args+=(--udp-port "$3")
fi

exec "$python_bin" -u "$script_dir/joint_monitor.py" \
    --config "$config_file" \
    --host "$host" \
    --port "$port" \
    --rate 50 \
    "${extra_args[@]}"
