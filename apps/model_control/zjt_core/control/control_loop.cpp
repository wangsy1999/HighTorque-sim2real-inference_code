// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "control/control_loop.hpp"

#include "control/walking_gait/walking_gait.hpp"

#include <memory>

namespace zjt_pi
{

    static std::unique_ptr<WalkingGait> walkGaitClass;

    void ZJTwalkingInit(double control_period, const std::string &urdf_path)
    {
        walkGaitClass = std::make_unique<WalkingGait>(urdf_path);
        walkGaitClass->setControlPeriodTime(control_period);
    }

    void ZJTwalkingLoop(UI::interface &user_interface, controller::PIState &robot_state)
    {
        if (!walkGaitClass)
        {
            ZJTwalkingInit(0.005, "");
        }
        walkGaitClass->ZJTgetWalkingGaitAndControlValue(user_interface, robot_state);
    }

} // namespace zjt_pi
