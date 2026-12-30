#!/usr/bin/env bash
# Copyright (c) 2026 Siyuan Wang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE
# ROS-free Mini Pi MuJoCo Sim2Sim launcher using standalone uv environment.
# Usage:
#   bash sim2sim/run.sh                           # Interactive manual control (default)
#   bash sim2sim/run.sh --monitor                 # Manual control + web monitor (:8765)
#   bash sim2sim/run.sh --auto-run --vx 0.3       # Auto walk
#   bash sim2sim/run.sh --headless --auto-run --vx 0.3 --duration 10
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

# Auto-build shared C++ PolicyCore if missing
if [[ ! -f "$script_dir/build/libhightorque_policy_core.so" ]]; then
    bash "$script_dir/build.sh"
fi

# On Wayland desktops with XWayland available ($DISPLAY set), prefer X11 for GLFW/GLX
# to avoid Wayland libdecor / window-position / EGL 0x502 warnings in MuJoCo viewer.
if [[ -n "${DISPLAY:-}" && -n "${WAYLAND_DISPLAY:-}" && -z "${SIM2SIM_USE_WAYLAND:-}" ]]; then
    unset WAYLAND_DISPLAY
    unset EGL_PLATFORM
    export XDG_SESSION_TYPE=x11
fi

exec uv run --project "$script_dir" python "$script_dir/run_sim2sim.py" "$@"
