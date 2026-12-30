// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// control/trajectory/StateEstimation/state_estimation.cpp
#include "state_estimation.hpp"

#include "control/utilityHLQ/utilityHLQ.hpp"

namespace StateEstimation
{
    ContactEstimator::ContactEstimator()
        : left_force_filter_(Eigen::Vector3d::Zero()),
          right_force_filter_(Eigen::Vector3d::Zero())
    {
    }

    Eigen::Vector3d ContactEstimator::solveForce(
        const Eigen::Matrix<double, 3, 6> &J,
        const Eigen::Matrix<double, 6, 1> &tau) const
    {
        Eigen::Matrix3d A = J * J.transpose();
        A.diagonal().array() += kContactDamping;
        // 由期望关节力矩反算足端力：tau = J^T * F。
        return A.ldlt().solve(J * tau);
    }

    void ContactEstimator::update(zjt_pi::controller::PIState &robot_state,
                                  double control_period,
                                  double gait_phase_time,
                                  double gait_phase_period, bool &switch_flag)
    {
        (void)control_period;
        auto &actual = robot_state.Actual;

        // 由当前实际关节雅可比和期望关节力矩反算足端力。
        const Eigen::Vector3d left_force_by_tau = solveForce(
            actual.LLeg.linkJacobian,
            robot_state.Target.LLeg.Joint_tau.block<6, 1>(0, 0));
        const Eigen::Vector3d right_force_by_tau = solveForce(
            actual.RLeg.linkJacobian,
            robot_state.Target.RLeg.Joint_tau.block<6, 1>(0, 0));

        const Eigen::Vector3d left_force_by_friction = solveForce(
            actual.LLeg.linkJacobian,
            kFootfriction * robot_state.Target.LLeg.Joint_vel.block<6, 1>(0, 0));
        const Eigen::Vector3d right_force_by_friction = solveForce(
            actual.RLeg.linkJacobian,
            kFootfriction * robot_state.Target.RLeg.Joint_vel.block<6, 1>(0, 0));
        // 期望足端加速度来自插值，避免使用实际加速度带来的抖动。
        // 触地力 ≈ 雅可比反算的末端力 - 足端惯性力。
        const Eigen::Vector3d left_inertial_force =
            kFootMass * robot_state.Target.LLeg.Foot_end_acc;
        const Eigen::Vector3d right_inertial_force =
            kFootMass * robot_state.Target.RLeg.Foot_end_acc;

        Eigen::Matrix<double, 3, 1> kGravity;
        kGravity << 0, 0, 9.81;
        const Eigen::Vector3d left_gravity_force = kFootMass * kGravity;
        const Eigen::Vector3d right_gravity_force = kFootMass * kGravity;

        const Eigen::Vector3d left_force =
            left_force_by_tau - left_inertial_force - left_gravity_force - left_force_by_friction;
        const Eigen::Vector3d right_force =
            right_force_by_tau - right_inertial_force - right_gravity_force - right_force_by_friction;

        const Eigen::Vector3d left_force_filtered =
            left_force_filter_.lowpass(left_force, kContactFilter);
        const Eigen::Vector3d right_force_filtered =
            right_force_filter_.lowpass(right_force, kContactFilter);

        actual.LLeg.Foot_end_force = left_force_filtered;
        actual.RLeg.Foot_end_force = right_force_filtered;

        const double left_contact_force = -left_force_filtered.z();
        const double right_contact_force = -right_force_filtered.z();
        const bool left_contact_raw = left_contact_force > kContactGate;
        const bool right_contact_raw = right_contact_force > kContactGate;

        const double hold_time =
            kContactHoldRatio * gait_phase_period;
        const double window_start_time =
            kContactWindowStartRatio * gait_phase_period;
        const double window_end_time =
            kContactWindowEndRatio * gait_phase_period;
        (void)gait_phase_time;

        // 进入 walk 后默认右脚先作为当前支撑脚。
        if (!initialized_)
        {
            initialized_ = true;
            current_support_right_ = true;
            state_time_ = 0.0;
        }

        state_time_ += control_period;

        // 只有当前支撑脚的状态在保持；另一只脚固定为 0。
        // 保持时间到后打开对侧检测窗口；窗口内检测到对侧就直接切换。
        bool switch_support = false;

        if (current_support_right_)
        {
            const bool in_window =
                state_time_ >= hold_time &&
                state_time_ >= window_start_time &&
                state_time_ < window_end_time;

            if (in_window && left_contact_raw)
                switch_support = true;

            // 窗口结束仍未检测到左脚，强制切换到左脚。
            if (state_time_ >= window_end_time)
                switch_support = true;
        }
        else
        {
            const bool in_window =
                state_time_ >= hold_time &&
                state_time_ >= window_start_time &&
                state_time_ < window_end_time;

            if (in_window && right_contact_raw)
                switch_support = true;

            // 窗口结束仍未检测到右脚，强制切换到右脚。
            if (state_time_ >= window_end_time)
                switch_support = true;
        }

        if (switch_support)
        {
            current_support_right_ = !current_support_right_;
            state_time_ = 0.0;
        }

        const bool left_contact = !current_support_right_;
        const bool right_contact = current_support_right_;

        if (left_contact)
            actual.LLeg.Foot_end_contact = 1;
        else
            actual.LLeg.Foot_end_contact = 0;

        if (right_contact)
            actual.RLeg.Foot_end_contact = 1;
        else
            actual.RLeg.Foot_end_contact = 0;

        switch_flag = switch_support;

        actual.ContactState = right_contact ? 1 : 2;
    }

    VelocityEstimator::VelocityEstimator()
    {
        velocity_.setZero();
        covariance_.setIdentity();
    }

    void VelocityEstimator::update(zjt_pi::controller::PIState &robot_state,
                                   double control_period)
    {
        auto &actual = robot_state.Actual;

        const Eigen::Matrix3d torso_rotation = utilityHLQ::RPY2ROT(
            actual.Torso.Torso_pos(3),
            actual.Torso.Torso_pos(4),
            actual.Torso.Torso_pos(5) * 0.0);

        const Eigen::Vector3d specific_force(
            actual.Torso.Torso_acc(0),
            actual.Torso.Torso_acc(1),
            actual.Torso.Torso_acc(2));
        const Eigen::Vector3d gravity_world(0.0, 0.0, -kGravity);
        const Eigen::Vector3d acceleration_world =
            torso_rotation * specific_force + gravity_world;

        // IMU 加速度作为过程模型，预测下一步线速度。
        velocity_ += acceleration_world * control_period;
        covariance_ += Eigen::Matrix3d::Identity() * kProcessNoise;

        const Eigen::Vector3d omega(
            actual.Torso.Torso_vel(3),
            actual.Torso.Torso_vel(4),
            actual.Torso.Torso_vel(5));

        // 脚端相对运动在 torso 系中，先加上转动项得到脚的绝对速度。
        const Eigen::Vector3d right_foot_velocity =
            actual.RLeg.Foot_end_vel +
            omega.cross(actual.RLeg.Foot_end_pos);
        const Eigen::Vector3d left_foot_velocity =
            actual.LLeg.Foot_end_vel +
            omega.cross(actual.LLeg.Foot_end_pos);

        // 按右腿支撑、左腿支撑、双足支撑分别选择参考基点。
        Eigen::Vector3d measured_velocity = Eigen::Vector3d::Zero();
        Eigen::Vector3d support_foot_position = Eigen::Vector3d::Zero();

        if (actual.ContactState == 1)
        {
            // 右腿单支撑（y 坐标取足底中心 Foot_frame_pos(1)，消除 r_calf -2.7mm 与 r_ankle_roll +2.7mm 偏置）
            measured_velocity = -torso_rotation * right_foot_velocity;
            support_foot_position = actual.RLeg.Foot_end_pos;
            support_foot_position(1) = actual.RLeg.Foot_frame_pos(1);
        }
        if (actual.ContactState == 2)
        {
            // 左腿单支撑
            measured_velocity = -torso_rotation * left_foot_velocity;
            support_foot_position = actual.LLeg.Foot_end_pos;
            support_foot_position(1) = actual.LLeg.Foot_frame_pos(1);
        }
        if (actual.ContactState == 3)
        {
            // 双足支撑：取左右脚运动的平均作为支撑参考。
            measured_velocity = -torso_rotation *
                                ((left_foot_velocity + right_foot_velocity) / 2.0);
            support_foot_position =
                (actual.LLeg.Foot_end_pos + actual.RLeg.Foot_end_pos) / 2.0;
            support_foot_position(1) =
                (actual.LLeg.Foot_frame_pos(1) + actual.RLeg.Foot_frame_pos(1)) / 2.0;
        }

        // 有支撑脚时，更新躯干相对支撑脚位置，并进行速度 Kalman 融合。
        if (actual.ContactState != 0)
        {
            torso_position_ = -torso_rotation * support_foot_position;

            Eigen::Matrix3d measurement_covariance =
                covariance_ +
                Eigen::Matrix3d::Identity() * kMeasurementNoise;
            Eigen::Matrix3d gain =
                covariance_ * measurement_covariance.inverse();

            velocity_ += gain * (measured_velocity - velocity_);
            covariance_ =
                (Eigen::Matrix3d::Identity() - gain) * covariance_;
        }

        // 输出 torso 系线速度，与角速度保持同一坐标系
        const Eigen::Vector3d velocity_body =
            torso_rotation.transpose() * velocity_;
        actual.Torso.Torso_vel(0) = velocity_body(0);
        actual.Torso.Torso_vel(1) = velocity_body(1);
        actual.Torso.Torso_vel(2) = velocity_body(2);

        // 前3项为 world 系下 torso 相对支撑脚的位置；
        // 双脚支撑时取两脚中点，无支撑时保持上一次结果。
        actual.Torso.Torso_pos(0) = torso_position_(0);
        actual.Torso.Torso_pos(1) = torso_position_(1);
        actual.Torso.Torso_pos(2) = torso_position_(2);
    }

    namespace
    {
        VelocityEstimator &velocityInstance()
        {
            static VelocityEstimator estimator;
            return estimator;
        }
        ContactEstimator &contactInstance()
        {
            static ContactEstimator estimator;
            return estimator;
        }
    }

    void velocityEstimator(zjt_pi::controller::PIState &robot_state,
                           double control_period)
    {
        velocityInstance().update(robot_state, control_period);
    }

    void contactDetective(zjt_pi::controller::PIState &robot_state,
                          double control_period,
                          double gait_phase_time,
                          double gait_phase_period, bool &switch_flag)
    {
        contactInstance().update(robot_state, control_period,
                                 gait_phase_time, gait_phase_period, switch_flag);
    }

    void resetEstimators()
    {
        velocityInstance() = VelocityEstimator();
        contactInstance() = ContactEstimator();
    }
}
