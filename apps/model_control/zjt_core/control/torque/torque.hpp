// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// control/torque/torque.hpp
//
// 根据 Actual / Target 做每关节 PD，结果写 Target.Joint_tau。

#ifndef ZJT_PI_CONTROL_TORQUE_HPP
#define ZJT_PI_CONTROL_TORQUE_HPP

#include "api/user_data.hpp"
#include "api/robot_model.hpp"
#include "api/ui_interface.hpp"
#include "control/pi_opt/dynamics/wbcAPI.hpp"
#include "control/torque/BasedPDController.hpp"
#include <iostream>
#include <string>
namespace zjt_pi
{

    class TorqueController
    {
    public:
        explicit TorqueController(const std::string &urdf_path = "");
        void calculateTorque(UI::interface &user_interface, controller::PIState &robot_state);

    private:
        Controller::PDController pd_torso[6];
        Controller::PDController pd_velocity[6];
        Controller::PDController pd_com[6];
        fn_wbc_trans wbctorque_cal;
    };

} // namespace zjt_pi

#endif // ZJT_PI_CONTROL_TORQUE_HPP
