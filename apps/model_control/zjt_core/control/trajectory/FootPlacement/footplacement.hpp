// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// control/trajectory/FootPlacement/footplacement.hpp
#ifndef ZJT_PI_CONTROL_FOOTPLACEMENT_HPP
#define ZJT_PI_CONTROL_FOOTPLACEMENT_HPP

#include <Eigen/Dense>
#include <iostream>
#include "api/robot_model.hpp"
#include "api/ui_interface.hpp"

namespace zjt_pi
{
    Eigen::Vector2d foot_placement_pd(
        controller::PIState &robot_state);
    Eigen::Vector2d foot_placement_lip(
        controller::PIState &robot_state,
        double dTimeSwing,
        double swing_time,
        double control_period = 0.004);
    void reset_foot_placement();
}

#endif // ZJT_PI_CONTROL_FOOTPLACEMENT_HPP
