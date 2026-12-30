#!/usr/bin/env bash
# Copyright (c) 2026 Siyuan Wang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

set -euo pipefail

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
root_dir="$(cd -- "$script_dir/../.." && pwd)"
build_dir="$script_dir/build"

cmake -S "$script_dir" -B "$build_dir" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build_dir" -j
"$build_dir/test_policy_core" "$root_dir/apps/locomotion/config/pi_locomotion.json"
echo "Built: $build_dir/libhightorque_policy_core.so"
echo "Built: $build_dir/libhightorque_model_control_core.so"
