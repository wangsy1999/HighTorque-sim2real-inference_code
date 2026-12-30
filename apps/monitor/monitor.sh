#!/usr/bin/env bash
# Zero-ROS read-only web joint monitor launcher (listens on local UDP 127.0.0.1:19870)
# Usage: bash apps/monitor/monitor.sh [HOST=0.0.0.0] [PORT=8765] [UDP_PORT=19870]
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
root_dir="$(cd -- "$script_dir/../.." && pwd)"
config_file="$root_dir/apps/locomotion/config/pi_locomotion.json"

host="${1:-0.0.0.0}"
port="${2:-8765}"
udp_port="${3:-19870}"
python_bin="${PYTHON_BIN:-python3}"

exec "$python_bin" -u "$script_dir/joint_monitor.py" \
    --config "$config_file" \
    --host "$host" \
    --port "$port" \
    --udp-port "$udp_port" \
    --rate 50
