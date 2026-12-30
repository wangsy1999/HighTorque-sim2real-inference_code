#!/usr/bin/env bash
# Copyright (c) 2026 Siyuan Wang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE
# ROS-free Mini Pi MuJoCo Sim2Sim launcher for the non-RL ZJT model controller.
set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

if [[ ! -f "$script_dir/build/libhightorque_model_control_core.so" ]]; then
    bash "$script_dir/build.sh"
fi

exec uv run --project "$script_dir" python "$script_dir/run_model_sim.py" "$@"
