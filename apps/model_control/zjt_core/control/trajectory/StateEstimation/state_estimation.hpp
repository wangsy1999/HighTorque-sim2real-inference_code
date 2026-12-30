// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// control/trajectory/StateEstimation/state_estimation.hpp
#ifndef ZJT_PI_CONTROL_STATE_ESTIMATION_HPP
#define ZJT_PI_CONTROL_STATE_ESTIMATION_HPP

#include <Eigen/Dense>

#include "api/robot_model.hpp"
#include "control/utilityHLQ/utilityHLQ.hpp"

namespace StateEstimation
{
    class ContactEstimator
    {
    public:
        ContactEstimator();
        // gait_phase_time 来自轨迹层的 dTimeTotal，会在每个支撑相清零；
        // gait_phase_period 是一个支撑相的长度。
        void update(zjt_pi::controller::PIState &robot_state,
                    double control_period,
                    double gait_phase_time,
                    double gait_phase_period, bool &switch_flag);

    private:
        static constexpr double kContactGate = 30.0;
        static constexpr double kContactFilter = 0.15;
        static constexpr double kContactDamping = 1.0e-4;
        static constexpr double kFootMass = 0.19027276 + 0.71242725; // footp + footr (kg), 261103 URDF
        static constexpr double kFootfriction = 0.8;

        // 通过关节期望力矩和雅可比反算足端力。
        Eigen::Vector3d solveForce(
            const Eigen::Matrix<double, 3, 6> &J,
            const Eigen::Matrix<double, 6, 1> &tau) const;

        utilityHLQ::Filter<Eigen::Vector3d> left_force_filter_;
        utilityHLQ::Filter<Eigen::Vector3d> right_force_filter_;

        // 全局双状态触地锁存：
        // 当前支撑脚保持 kContactHoldRatio * 支撑相；
        // 之后到 kContactWindowStartRatio ~ kContactWindowEndRatio 之间
        // 允许检测对侧触地；窗口结束仍未检测到则强制切换。
        static constexpr double kContactHoldRatio = 0.80;
        static constexpr double kContactWindowStartRatio = 0.80;
        static constexpr double kContactWindowEndRatio = 1.02;

        bool initialized_ = false;
        bool current_support_right_ = true;
        double state_time_ = 0.0;
    };

    class VelocityEstimator
    {
    public:
        VelocityEstimator();
        // Torso_vel 前3项：torso 系线速度
        // Torso_pos 前3项：world 系下 torso 相对支撑脚的位置
        void update(zjt_pi::controller::PIState &robot_state, double control_period);

    private:
        static constexpr double kGravity = 9.81;
        static constexpr double kProcessNoise = 0.01;
        static constexpr double kMeasurementNoise = 0.05;

        Eigen::Vector3d velocity_ = Eigen::Vector3d::Zero();
        Eigen::Vector3d torso_position_ = Eigen::Vector3d::Zero();
        Eigen::Matrix3d covariance_ = Eigen::Matrix3d::Identity();
    };

    void contactDetective(zjt_pi::controller::PIState &robot_state,
                          double control_period,
                          double gait_phase_time,
                          double gait_phase_period, bool &switch_flag);
    void velocityEstimator(zjt_pi::controller::PIState &robot_state, double control_period);
    void resetEstimators();
}

#endif // ZJT_PI_CONTROL_STATE_ESTIMATION_HPP
