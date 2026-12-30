// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include "pi_model_control_options.h"

#include <array>
#include <vector>

namespace pi_model_control
{

// Joint order conversion helpers:
//   Robot order (pi_common / MotorServo): [L0..5, R0..5]
//   ZJT order   (ZjtPiRuntime):           [R0..5, L0..5]
std::array<double, 12> robotToZjtOrder(const std::vector<double>& rbt);
std::vector<double> zjtToRobotOrder(const std::array<double, 12>& zjt);

const char* zjtModeToString(int mode);

int runController(const Options& options);

} // namespace pi_model_control
