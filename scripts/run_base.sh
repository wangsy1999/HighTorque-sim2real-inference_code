#!/usr/bin/env bash
# Zero-ROS resident base service + read-only web monitor (forwards to ./pi)
set -euo pipefail

root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
monitor_pid=""
cleanup() {
    if [[ -n "$monitor_pid" ]] && kill -0 "$monitor_pid" 2>/dev/null; then
        kill "$monitor_pid" 2>/dev/null || true
        wait "$monitor_pid" 2>/dev/null || true
    fi
}
trap cleanup EXIT INT TERM

bash "$root_dir/apps/monitor/monitor.sh" 0.0.0.0 8765 19870 &
monitor_pid=$!

"$root_dir/pi" base "$@"
