// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// control/trajectory/FootPlacement/footplacement.cpp
#include "footplacement.hpp"

#include "control/torque/BasedPDController.hpp"
#include "control/utilityHLQ/utilityHLQ.hpp"

#include <cmath>

namespace zjt_pi
{
    Eigen::Vector2d foot_placement_pd(controller::PIState &robot_state)
    {
        static Controller::PDController pd_x(0.25, 0.0, 0.0);
        static Controller::PDController pd_y(0.25, 0.0, 0.0);
        static double last_vx = 0.0;
        static double last_vy = 0.0;

        const double vx = robot_state.Actual.Torso.Torso_vel(0);
        const double vy = robot_state.Actual.Torso.Torso_vel(1);

        const double ref_vx = robot_state.Target.Torso.Torso_vel(0);
        const double ref_vy = robot_state.Target.Torso.Torso_vel(1);

        // P 项：实际速度与参考速度的误差
        // D 项：当前速度与上一周期速度的差
        const double feedback_x = pd_x.getPDControlValue(vx - ref_vx, 0.0, vx - last_vx, 0.0);
        const double feedback_y = pd_y.getPDControlValue(vy - ref_vy, 0.0, vy - last_vy, 0.0);

        const double foot_x = utilityHLQ::bound<double>(feedback_x, 0.2, -0.2);
        const double foot_y = utilityHLQ::bound<double>(feedback_y, 0.2, -0.2);

        last_vx = vx;
        last_vy = vy;

        return Eigen::Vector2d(foot_x, foot_y);
    }
    namespace
    {
        double g_vx_err_int = 0.0;
        double g_last_vx_err = 0.0;
        double g_last_vy_err = 0.0;
        double g_vy_err_lpf = 0.0;
        double g_vy_err_int = 0.0;
        double g_fp_elapsed = 0.0;
    }

    void reset_foot_placement()
    {
        g_vx_err_int = 0.0;
        g_last_vx_err = 0.0;
        g_last_vy_err = 0.0;
        g_vy_err_lpf = 0.0;
        g_vy_err_int = 0.0;
        g_fp_elapsed = 0.0;
    }

    Eigen::Vector2d foot_placement_lip(controller::PIState &robot_state, double dTimeSwing, double swing_time, double control_period)
    {
        auto &actual = robot_state.Actual;

        // 参考 zjt_pi_new_RT：有效倒立摆质心高度约 0.30m
        const double height = 0.30;
        const double omega = std::sqrt(9.81 / height);

        // Actual.Torso.Torso_vel 是 torso 系速度，转到去偏航的水平 world 系。
        const Eigen::Matrix3d torso_rotation = utilityHLQ::RPY2ROT(actual.Torso.Torso_pos(3), actual.Torso.Torso_pos(4), actual.Torso.Torso_pos(5) * 0.0);

        const Eigen::Vector3d torso_relative = actual.Torso.Torso_pos.head<3>();
        const Eigen::Vector3d velocity_world = torso_rotation * actual.Torso.Torso_vel.head<3>();

        // 状态估计里：torso_relative = -R * support_foot_position
        const Eigen::Vector3d support_foot_base = -(torso_rotation.transpose() * torso_relative);

        // 参考 zjt_pi_new_RT 的平滑指数 DCM 预测公式：
        // xi(T) = (torso_rel + v/omega) * (1 + 0.1 * (exp(omega * T_rem) - 1))
        const double remaining_time = std::max(0.0, swing_time - dTimeSwing);
        const Eigen::Vector3d predicted_relative_world =
            (torso_relative + velocity_world / omega) * (1.0 + 0.10 * (std::exp(omega * remaining_time) - 1.0));

        // 转回 base/torso 坐标系
        const Eigen::Vector3d target_base = support_foot_base + torso_rotation.transpose() * predicted_relative_world;

        // 参考 zjt_pi_new_RT：在 DCM 预测落脚点后叠加轻量 PD 速度误差反馈（前后加极慢积分消静差）
        static Controller::PDController pd_x(0.12, 0.05, 0.0);
        static Controller::PDController pd_y(0.05, 0.05, 0.0);

        const double vx_error = velocity_world(0) - robot_state.Target.Torso.Torso_vel(0);
        const double vy_error = velocity_world(1) - robot_state.Target.Torso.Torso_vel(1);
        const double dvx_error = vx_error - g_last_vx_err;
        const double dvy_error = vy_error - g_last_vy_err;
        const double dt = (control_period > 0.0) ? control_period : 0.004;
        g_fp_elapsed += dt;
        g_vx_err_int = utilityHLQ::bound<double>(g_vx_err_int + vx_error * dt, 0.15, -0.15);
        g_last_vx_err = vx_error;
        g_last_vy_err = vy_error;

        // 低通滤除步态周期侧摆（tau = 0.8s），再用带相角超前零点的慢速 PI（相位裕度 > 85°）
        // 消除各速段的稳态侧向漂移且无超调；限幅 ±6mm 确保不影响侧向动态稳定。
        const double alpha_lpf = dt / (0.8 + dt);
        g_vy_err_lpf += alpha_lpf * (vy_error - g_vy_err_lpf);
        if (g_fp_elapsed > 0.8)
        {
            g_vy_err_int = utilityHLQ::bound<double>(g_vy_err_int + g_vy_err_lpf * dt, 1.5, -1.5);
        }

        const double ki_x = 0.18;
        const double kp_vy_lpf = 0.008;
        const double ki_y = 0.006;
        const double trim_y = (g_fp_elapsed > 0.8)
            ? utilityHLQ::bound<double>(kp_vy_lpf * g_vy_err_lpf + ki_y * g_vy_err_int, 0.006, -0.006)
            : 0.0;
        const double feedback_x = utilityHLQ::bound<double>(
            pd_x.getPDControlValue(vx_error, 0.0, dvx_error, 0.0) + ki_x * g_vx_err_int, 0.12, -0.12);
        const double feedback_y = utilityHLQ::bound<double>(
            pd_y.getPDControlValue(vy_error, 0.0, dvy_error, 0.0) + trim_y, 0.06, -0.06);

        return target_base.head<2>() + Eigen::Vector2d(feedback_x, feedback_y);
    }
}
