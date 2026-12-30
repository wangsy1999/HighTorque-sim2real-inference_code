#!/usr/bin/env bash
# Copyright (c) 2026 Jintao Zhang
# Author: Jintao Zhang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

# No-ROS PyQt5 console for HighTorque model control.
#
# Telemetry UDP: default 19870 (node/sim -> console)
# Command UDP:   default 19871 (console -> node/sim)
#
# The MuJoCo venv does not necessarily contain PyQt5/matplotlib, so this
# launcher prefers a Python that has them (system python3 on most machines).
set -euo pipefail

root_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"

py="${CONSOLE_PYTHON:-}"
if [[ -n "$py" ]]; then
    if ! "$py" -c 'import PyQt5, matplotlib, numpy' >/dev/null 2>&1; then
        echo "CONSOLE_PYTHON=$py lacks PyQt5/matplotlib/numpy" >&2
        exit 1
    fi
else
    for cand in "$root_dir/common/console/.venv/bin/python" python3 /usr/bin/python3 "$root_dir/.venv/bin/python"; do
        if command -v "$cand" >/dev/null 2>&1 && \
           "$cand" -c 'import PyQt5, matplotlib, numpy' >/dev/null 2>&1; then
            py="$cand"
            break
        fi
    done
fi

if [[ -z "$py" ]]; then
    echo "Console requires Python with PyQt5, matplotlib and numpy." >&2
    echo "Debian/Ubuntu: sudo apt install python3-pyqt5 python3-matplotlib python3-numpy" >&2
    exit 1
fi

if [[ -z "${QT_QPA_PLATFORM:-}" && -n "${WAYLAND_DISPLAY:-}" ]]; then
    if "$py" -c 'import os, PyQt5; p = os.path.join(os.path.dirname(PyQt5.__file__), "Qt5", "plugins", "platforms", "libqwayland-generic.so"); raise SystemExit(0 if os.path.exists(p) else 1)' >/dev/null 2>&1; then
        export QT_QPA_PLATFORM=wayland
    fi
fi

exec "$py" -u "$root_dir/common/console/zjt_pi_console.py" \
    --config "$root_dir/apps/model_control/config/pi_model_control.json" \
    "$@"
