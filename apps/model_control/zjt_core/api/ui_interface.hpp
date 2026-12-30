// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// api/ui_interface.hpp
//
// 控制器侧的用户接口：
//   nRobotState / nFlagProtect
//   ndesired_*：控制器实际使用的期望速度/位置/姿态
//
// 通信侧的原始用户数据在 UserData::user_interface。

#ifndef ZJT_PI_CONTROL_UI_INTERFACE_HPP
#define ZJT_PI_CONTROL_UI_INTERFACE_HPP

#include "api/user_data.hpp"

namespace zjt_pi
{
    namespace UI
    {

        struct interface
        {
            int nRobotState = rs_wait;
            int nFlagProtect = 0;

            double ndesired_vx = 0.0;
            double ndesired_vy = 0.0;
            double ndesired_wz = 0.0;

            double ndesired_x = 0.0;
            double ndesired_y = 0.0;
            double ndesired_z = 0.0;

            double ndesired_roll = 0.0;
            double ndesired_pitch = 0.0;
            double ndesired_yaw = 0.0;

            double ndesired_rfoot_x = 0.0;
            double ndesired_rfoot_y = 0.0;
            double ndesired_rfoot_z = 0.0;

            double ndesired_lfoot_x = 0.0;
            double ndesired_lfoot_y = 0.0;
            double ndesired_lfoot_z = 0.0;
            double traj_finish_flag = 0;
        };

    } // namespace UI
} // namespace zjt_pi

#endif // ZJT_PI_CONTROL_UI_INTERFACE_HPP
