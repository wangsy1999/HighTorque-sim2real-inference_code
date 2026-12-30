// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// control/walking_gait/walking_gait.hpp
//
// 步态调度：根据 UI::interface 的命令选择轨迹，
// 轨迹写 Target，再由 torque 写 Target.Joint_tau。

#ifndef ZJT_PI_CONTROL_WALKING_GAIT_HPP
#define ZJT_PI_CONTROL_WALKING_GAIT_HPP

#include "api/robot_model.hpp"
#include "api/ui_interface.hpp"
#include "control/torque/torque.hpp"
#include "control/trajectory/trajectory.hpp"

#include <string>

namespace zjt_pi
{

    class WalkingGait
    {
    public:
        explicit WalkingGait(const std::string &urdf_path = "");

        void setControlPeriodTime(double period_sec);
        void ZJTgetWalkingGaitAndControlValue(
            UI::interface &user_interface,
            controller::PIState &robot_state);

    private:
        Trajectory trajectory_;
        TorqueController torque_;
        int last_command_ = -1;
    };

} // namespace zjt_pi

#endif // ZJT_PI_CONTROL_WALKING_GAIT_HPP
