// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// api/robot_model.hpp
//
// 真正的机器人状态模型：
//   Actual：由 API 从 UserData 的实测桥接量填入
//   Target：由控制算法写入
//
// UserData 只负责桥接；控制算法只使用这里的 Actual / Target。

#ifndef ZJT_PI_CONTROL_ROBOT_MODEL_HPP
#define ZJT_PI_CONTROL_ROBOT_MODEL_HPP

#include <cstddef>

#include <Eigen/Dense>

namespace zjt_pi
{
    namespace controller
    {

        struct LegState
        {
            Eigen::VectorXd Joint_pos;
            Eigen::VectorXd Joint_vel;
            Eigen::VectorXd Joint_acc;
            Eigen::VectorXd Joint_tau;
            // Total torque remains available to the contact estimator.
            Eigen::Matrix<double, 6, 1> feedforward = Eigen::Matrix<double, 6, 1>::Zero();
            Eigen::Matrix<double, 6, 1> kp = Eigen::Matrix<double, 6, 1>::Zero();
            Eigen::Matrix<double, 6, 1> kd = Eigen::Matrix<double, 6, 1>::Zero();

            Eigen::Vector3d Foot_end_pos = Eigen::Vector3d::Zero();
            Eigen::Vector3d Foot_frame_pos = Eigen::Vector3d::Zero();
            Eigen::Vector3d Foot_end_vel = Eigen::Vector3d::Zero();
            Eigen::Vector3d Foot_end_acc = Eigen::Vector3d::Zero();
            Eigen::Vector3d Foot_end_force = Eigen::Vector3d::Zero();
            Eigen::Matrix<double, 3, 6> linkJacobian =
                Eigen::Matrix<double, 3, 6>::Zero();

            Eigen::Matrix<double, 6, 6> FullJacobian =
                Eigen::Matrix<double, 6, 6>::Zero();

            int Foot_end_contact;

            // CoM relative to this foot, expressed in world frame.
            Eigen::Vector3d CoM_pos = Eigen::Vector3d::Zero();
            Eigen::Vector3d CoM_vel = Eigen::Vector3d::Zero();

            void resize(std::size_t n)
            {
                Joint_pos.setZero(static_cast<Eigen::Index>(n));
                Joint_vel.setZero(static_cast<Eigen::Index>(n));
                Joint_acc.setZero(static_cast<Eigen::Index>(n));
                Joint_tau.setZero(static_cast<Eigen::Index>(n));
            }
        };

        struct TorsoState
        {
            Eigen::Matrix<double, 6, 1> Torso_pos = Eigen::Matrix<double, 6, 1>::Zero();
            Eigen::Matrix<double, 6, 1> Torso_vel = Eigen::Matrix<double, 6, 1>::Zero();
            Eigen::Matrix<double, 6, 1> Torso_acc = Eigen::Matrix<double, 6, 1>::Zero();
        };

        struct RobotState
        {
            TorsoState Torso;
            LegState RLeg;
            LegState LLeg;
            // Whole-body CoM, world frame, base position treated as zero.
            Eigen::Vector3d CoM_pos = Eigen::Vector3d::Zero();
            Eigen::Vector3d CoM_vel = Eigen::Vector3d::Zero();
            int ContactState;
        };

        struct PIState
        {
            RobotState Actual;
            RobotState Target;
            Eigen::Vector3d DCM_pos = Eigen::Vector3d::Zero();
        };

    } // namespace controller
} // namespace zjt_pi

#endif // ZJT_PI_CONTROL_ROBOT_MODEL_HPP
