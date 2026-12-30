// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "api/zjt_pi_runtime.hpp"

#include "control/control_loop.hpp"

#include <algorithm>

namespace zjt_pi
{

    ZjtPiRuntime::ZjtPiRuntime(double controlPeriodSec, const std::string &urdfPath)
    {
        robotState_.Actual.RLeg.resize(kJointNum);
        robotState_.Actual.LLeg.resize(kJointNum);
        robotState_.Target.RLeg.resize(kJointNum);
        robotState_.Target.LLeg.resize(kJointNum);

        desired_.command = rs_wait;
        userData_.user_interface = desired_;
        ZJTwalkingInit(controlPeriodSec, urdfPath);
    }

    void ZjtPiRuntime::setSensor(
        const std::array<double, kJointNum * kLegNum> &q,
        const std::array<double, kJointNum * kLegNum> &dq,
        const std::array<double, kJointNum * kLegNum> &tau,
        double roll, double pitch, double yaw,
        double wx, double wy, double wz,
        double ax, double ay, double az)
    {
        for (int i = 0; i < kJointNum; ++i)
        {
            userData_.leg_actual_joint_angle[RIGHT][i] = q[static_cast<size_t>(i)];
            userData_.leg_actual_joint_velocity[RIGHT][i] = dq[static_cast<size_t>(i)];
            userData_.leg_actual_joint_torque[RIGHT][i] = tau[static_cast<size_t>(i)];

            userData_.leg_actual_joint_angle[LEFT][i] = q[static_cast<size_t>(kJointNum + i)];
            userData_.leg_actual_joint_velocity[LEFT][i] = dq[static_cast<size_t>(kJointNum + i)];
            userData_.leg_actual_joint_torque[LEFT][i] = tau[static_cast<size_t>(kJointNum + i)];
        }

        userData_.fRoll = roll;
        userData_.fPitch = pitch;
        userData_.fYaw = yaw;
        userData_.fWx = wx;
        userData_.fWy = wy;
        userData_.fWz = wz;
        userData_.fAx = ax;
        userData_.fAy = ay;
        userData_.fAz = az;
    }

    void ZjtPiRuntime::setDesired(const UserInterface &desired)
    {
        desired_ = desired;
    }

    void ZjtPiRuntime::step()
    {
        userData_.user_interface = desired_;

        api_.StateZjtPiRunning(userData_, robotState_, uiState_);

        // Filter only the feedforward channel. Never carry support torque into swing.
        for (int j = 0; j < kJointNum * kLegNum; ++j)
        {
            const auto &leg = j < kJointNum ? robotState_.Target.RLeg : robotState_.Target.LLeg;
            const int k = j % kJointNum;
            const bool continuous = mit_.kp[j] == leg.kp(k) && mit_.kd[j] == leg.kd(k);
            const double history = continuous && (mode() == rs_walk || mode() == rs_stand) ? 0.1 : 0.0;
            mit_.kp[j] = leg.kp(k);
            mit_.kd[j] = leg.kd(k);
            mit_.feedforward[j] = (1.0 - history) * leg.feedforward(k) + history * mit_.feedforward[j];
        }

        for (int i = 0; i < kJointNum; ++i)
        {
            targetPos_[static_cast<size_t>(i)] = userData_.leg_target_joint_angle[RIGHT][i];
            targetVel_[static_cast<size_t>(i)] = userData_.leg_target_joint_velocity[RIGHT][i];
            targetTau_[static_cast<size_t>(i)] = userData_.leg_target_joint_torque[RIGHT][i];

            targetPos_[static_cast<size_t>(kJointNum + i)] =
                userData_.leg_target_joint_angle[LEFT][i];
            targetVel_[static_cast<size_t>(kJointNum + i)] =
                userData_.leg_target_joint_velocity[LEFT][i];
            targetTau_[static_cast<size_t>(kJointNum + i)] =
                userData_.leg_target_joint_torque[LEFT][i];
        }
    }

} // namespace zjt_pi
