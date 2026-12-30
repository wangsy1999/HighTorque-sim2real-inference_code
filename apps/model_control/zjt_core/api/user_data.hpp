// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// api/user_data.hpp
//
// 桥接数据：
//   ROS feedback_ -> leg_actual_*
//   leg_actual_*  -> robot_state.Actual
//   robot_state.Target -> leg_target_*
//   leg_target_*  -> JointCommand

#ifndef ZJT_PI_CONTROL_USER_DATA_HPP
#define ZJT_PI_CONTROL_USER_DATA_HPP

#include <array>

namespace zjt_pi
{

    enum LegSide
    {
        RIGHT = 0,
        LEFT = 1
    };

    constexpr int kLegNum = 2;
    constexpr int kJointNum = 6;

    enum HLQRobotState
    {
        rs_free = 0,
        rs_wait,
        rs_reset,
        rs_stand,
        rs_walk,
        rs_stop,
        rs_test,
        rs_iktest
    };

    struct UserInterface
    {
        int command = rs_wait;

        double desired_vx = 0.0;
        double desired_vy = 0.0;
        double desired_wz = 0.0;

        double desired_x = 0.0;
        double desired_y = 0.0;
        double desired_z = 0.0;

        double desired_roll = 0.0;
        double desired_pitch = 0.0;
        double desired_yaw = 0.0;

        double desired_rfoot_x = 0.0;
        double desired_rfoot_y = 0.0;
        double desired_rfoot_z = 0.0;

        double desired_lfoot_x = 0.0;
        double desired_lfoot_y = 0.0;
        double desired_lfoot_z = 0.0;
    };

    struct UserData
    {
        double leg_actual_joint_angle[kLegNum][kJointNum] = {};
        double leg_actual_joint_velocity[kLegNum][kJointNum] = {};
        double leg_actual_joint_torque[kLegNum][kJointNum] = {};

        double leg_target_joint_angle[kLegNum][kJointNum] = {};
        double leg_target_joint_velocity[kLegNum][kJointNum] = {};
        double leg_target_joint_torque[kLegNum][kJointNum] = {};

        double FootFT[kLegNum][6] = {};

        // 仅用于 MuJoCo 脚底着色：每只脚是否触地。
        // 实机实验时可以删除或注释掉，不影响控制主流程。
        int leg_actual_contact[kLegNum] = {};
        double DCM_pos[2] = {};

        double fRoll = 0.0;
        double fPitch = 0.0;
        double fYaw = 0.0;
        double fAx = 0.0;
        double fAy = 0.0;
        double fAz = 0.0;
        double fWx = 0.0;
        double fWy = 0.0;
        double fWz = 0.0;

        std::array<double, 3> realtorsopos = {0.0, 0.0, 0.0};
        std::array<double, 3> realtorsovel = {0.0, 0.0, 0.0};

        UserInterface user_interface;
    };

} // namespace zjt_pi

#endif // ZJT_PI_CONTROL_USER_DATA_HPP
