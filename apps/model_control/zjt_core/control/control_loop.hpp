// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// control/control_loop.hpp
//
// 你以后主要修改这个文件/control_loop.cpp。

#ifndef ZJT_PI_CONTROL_LOOP_HPP
#define ZJT_PI_CONTROL_LOOP_HPP

#include "api/robot_model.hpp"
#include "api/ui_interface.hpp"
#include "api/user_data.hpp"

#include <string>

namespace zjt_pi
{

void ZJTwalkingInit(double control_period, const std::string& urdf_path = "");
void ZJTwalkingLoop(UI::interface& user_interface,
                    controller::PIState& robot_state);

}  // namespace zjt_pi

#endif  // ZJT_PI_CONTROL_LOOP_HPP
