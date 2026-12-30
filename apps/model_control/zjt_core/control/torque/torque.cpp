// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "control/torque/torque.hpp"

#include <algorithm>

#include "control/utilityHLQ/utilityHLQ.hpp"
#include "control/pi_opt/wrenchassign/fn_torso_trans.hpp"

namespace zjt_pi
{

    // Pi_S_12L0A0G0H0W_261103.urdf 各连杆质量之和，单位 kg。
    static constexpr double kRobotMass = 8.49316616;
    // 仅缩放输出线性力的 PD 增益，保持原 6.94 kg 模型的单位质量反馈。
    static constexpr double kForceScale = kRobotMass / 6.94;

    // 每个腿 6 个关节：P / D / I
    static const double homeposZJTlegjointPDparameter[3][6] = {
        {60, 60, 60, 60, 35, 35},
        {0.8, 0.8, 0.8, 0.8, 1.2, 0.5},
        {0, 0, 0, 0, 0, 0}};

    static const double fixedZJTlegjointPDparameter[3][6] = {
        {50, 50, 50, 50, 20, 20},
        {1, 1, 1, 1, 0.5, 0.5},
        {0, 0, 0, 0, 0, 0}};

    static const double torsoZJTPDparameter[3][6] = {
        {0, 0, 100 * kForceScale, 100, 100, 25}, // 参考 zjt_pi_new_RT 机身姿态刚度，并保留 yaw 航向锁防跑偏
        {0, 0, 8.0 * kForceScale, 6.0, 5.0, 5.0},
        {0, 0, 0, 0, 0, 0}};

    static const double supportZJTlegPDparameter[3][6] = {
        {1, 1, 1, 1, 1, 1},
        {0.5, 0.5, 0.5, 0.5, 0.1, 0.1},
        {0, 0, 0, 0, 0, 0}};

    static const double swingZJTlegPDparameter[3][6] = {
        {45, 45, 45, 45, 10, 10},
        {1.2, 1.2, 1.2, 1.2, 0.5, 0.5},
        {0, 0, 0, 0, 0, 0}};

    static const double velocityZJTjointPDparameter[3][6] = {
        {0, 0, 0.0, 0.0, 0, 0}, // xyzrpy只对zrp做PD反馈控制
        {-4, 0, 0.0, 0.0, 0, 0},
        {0, 0, 0, 0, 0, 0}};

    static const double wbcZJTcomPDparameter[3][6] = {
        {2, 2, 0.0, 60 * kForceScale, 60 * kForceScale, 60 * kForceScale},
        {0.5, 0.5, 0.0, 12 * kForceScale, 12 * kForceScale, 10 * kForceScale},
        {0, 0, 0, 0, 0, 0}};

    TorqueController::TorqueController(const std::string &urdf_path)
        : wbctorque_cal(urdf_path)
    {
        for (int i = 0; i < 6; ++i)
        {
            pd_torso[i].setPDParamter(torsoZJTPDparameter[0][i],
                                      torsoZJTPDparameter[1][i],
                                      torsoZJTPDparameter[2][i]);

            pd_velocity[i].setPDParamter(velocityZJTjointPDparameter[0][i],
                                         velocityZJTjointPDparameter[1][i],
                                         velocityZJTjointPDparameter[2][i]);

            pd_com[i].setPDParamter(wbcZJTcomPDparameter[0][i],
                                    wbcZJTcomPDparameter[1][i],
                                    wbcZJTcomPDparameter[2][i]);
        }
    }

    static void setGains(controller::LegState &leg, const double gains[3][6], double scale = 1.0)
    {
        for (int i = 0; i < 6; ++i)
        {
            leg.kp(i) = scale * gains[0][i];
            leg.kd(i) = scale * gains[1][i];
        }
    }

    static void composeTorque(controller::LegState &target, const controller::LegState &actual)
    {
        target.feedforward = target.Joint_tau;
        target.Joint_tau += target.kp.cwiseProduct(target.Joint_pos - actual.Joint_pos)
                          + target.kd.cwiseProduct(target.Joint_vel - actual.Joint_vel);
    }

    void TorqueController::calculateTorque(UI::interface &user_interface, controller::PIState &robot_state)
    {

        auto &right = robot_state.Target.RLeg;
        auto &left = robot_state.Target.LLeg;
        for (auto *leg : {&right, &left})
        {
            leg->Joint_tau.setZero();
            leg->kp.setZero();
            leg->kd.setZero();
        }
        switch (user_interface.nRobotState)
        {
        case rs_reset:
        case rs_test:
        case rs_iktest:
        {
            setGains(right, homeposZJTlegjointPDparameter);
            setGains(left, homeposZJTlegjointPDparameter);
        }
        break;

        case rs_walk:
        {
            robot_state.Target.RLeg.Joint_tau.setZero();
            robot_state.Target.LLeg.Joint_tau.setZero();
            const double target_height = utilityHLQ::bound<double>(
                robot_state.Target.Torso.Torso_pos(2), robot_state.Actual.Torso.Torso_pos(2) + 0.05, robot_state.Actual.Torso.Torso_pos(2) - 0.05);

            double balance_torso_z = pd_torso[2].getPDControlValue(
                target_height, robot_state.Actual.Torso.Torso_pos[2],
                0.0, robot_state.Actual.Torso.Torso_vel[2]);

            double balance_torso_roll = pd_torso[3].getPDControlValue(robot_state.Target.Torso.Torso_pos[3] - 0.0 * (robot_state.Actual.ContactState * 0.5 - 1), robot_state.Actual.Torso.Torso_pos[3], 0.0, robot_state.Actual.Torso.Torso_vel[3]); // roll
            double balance_torso_pitch = pd_torso[4].getPDControlValue(robot_state.Target.Torso.Torso_pos[4], robot_state.Actual.Torso.Torso_pos[4], 0.0, robot_state.Actual.Torso.Torso_vel[4]);
            const double yaw_err = std::atan2(
                std::sin(robot_state.Target.Torso.Torso_pos[5] - robot_state.Actual.Torso.Torso_pos[5]),
                std::cos(robot_state.Target.Torso.Torso_pos[5] - robot_state.Actual.Torso.Torso_pos[5]));
            double balance_torso_yaw = pd_torso[5].getPDControlValue(
                yaw_err, 0.0, robot_state.Target.Torso.Torso_vel[5], robot_state.Actual.Torso.Torso_vel[5]);
            //

            static fn_torso_trans wrench_optimizer;

            // 参考 zjt_pi_new_RT：纯 LIPM 支撑力前馈（无额外单侧 CoP 偏置）
            double gravity_acc = 9.81;
            const double lip_z = target_height + 0.03; // 等效质心高 ≈ 0.31m
            Eigen::Vector3d force_by_LIPM = {0.0, 0.0, 0.0};
            force_by_LIPM(0) = kRobotMass * (gravity_acc / lip_z) * robot_state.Actual.Torso.Torso_pos[0];
            force_by_LIPM(1) = kRobotMass * (gravity_acc / lip_z) * robot_state.Actual.Torso.Torso_pos[1];
            force_by_LIPM(2) = kRobotMass * gravity_acc + balance_torso_z;

            Eigen::Matrix<double, 6, 1> wrench_net;
            wrench_net << force_by_LIPM, balance_torso_roll, balance_torso_pitch, balance_torso_yaw;

            if (robot_state.Actual.ContactState == 1) // right support
            {
                // 上身 wrench -> 足端 wrench（Rfootr frame，与 FullJacobian_right_output 和 CoP 坐标系一致）-> QP 优化。
                Eigen::Matrix<double, 6, 1> right_wrench = -wrench_optimizer.wrenchopt(wrench_net, robot_state.Actual.RLeg.Foot_frame_pos, true);

                // wrench_opt,使用torso
                robot_state.Target.RLeg.Joint_tau.block<6, 1>(0, 0) =
                    robot_state.Actual.RLeg.FullJacobian.block<6, 6>(0, 0).transpose() * right_wrench;

                robot_state.Target.RLeg.Joint_tau[4] += pd_velocity[0].getPDControlValue(0.0, 0.0, robot_state.Target.Torso.Torso_vel(0), robot_state.Actual.Torso.Torso_vel[0]);
                robot_state.Target.RLeg.Joint_tau[5] += pd_velocity[1].getPDControlValue(0.0, 0.0, robot_state.Target.Torso.Torso_vel(1), robot_state.Actual.Torso.Torso_vel[1]);

                setGains(right, supportZJTlegPDparameter);
                setGains(left, swingZJTlegPDparameter);

                // robot_state.Target.RLeg.Joint_tau[0] += robot_state.Target.LLeg.Joint_tau[0];
                // robot_state.Target.RLeg.Joint_tau[1] += robot_state.Target.LLeg.Joint_tau[1];
                // robot_state.Target.RLeg.Joint_tau[2] += robot_state.Target.LLeg.Joint_tau[2];
            }

            if (robot_state.Actual.ContactState == 2) // left support
            {
                Eigen::Matrix<double, 6, 1> left_wrench = -wrench_optimizer.wrenchopt(wrench_net, robot_state.Actual.LLeg.Foot_frame_pos, false);
                robot_state.Target.LLeg.Joint_tau.block<6, 1>(0, 0) =
                    robot_state.Actual.LLeg.FullJacobian.block<6, 6>(0, 0).transpose() * left_wrench;

                robot_state.Target.LLeg.Joint_tau[4] += pd_velocity[0].getPDControlValue(0.0, 0.0, robot_state.Target.Torso.Torso_vel(0), robot_state.Actual.Torso.Torso_vel[0]);
                robot_state.Target.LLeg.Joint_tau[5] += pd_velocity[1].getPDControlValue(0.0, 0.0, robot_state.Target.Torso.Torso_vel(1), robot_state.Actual.Torso.Torso_vel[1]);

                setGains(left, supportZJTlegPDparameter);
                setGains(right, swingZJTlegPDparameter);
                // robot_state.Target.LLeg.Joint_tau[0] += robot_state.Target.RLeg.Joint_tau[0];
                // robot_state.Target.LLeg.Joint_tau[1] += robot_state.Target.RLeg.Joint_tau[1];
                // robot_state.Target.LLeg.Joint_tau[2] += robot_state.Target.RLeg.Joint_tau[2];
            }

            // if (robot_state.Actual.ContactState == 3) // double support
            // {
            //     // 按实际足端法向力分配双支撑控制需求，限制非负并归一化。
            //     const double left_force_z = std::max(
            //         0.0, robot_state.Actual.LLeg.Foot_end_force(2));
            //     const double right_force_z = std::max(
            //         0.0, robot_state.Actual.RLeg.Foot_end_force(2));
            //     const double total_force_z = left_force_z + right_force_z;

            //     double k_left = 0.5;
            //     if (total_force_z > 1)
            //         k_left = left_force_z / total_force_z;
            //     const double k_right = 1.0 - k_left;

            //     robot_state.Target.LLeg.Joint_tau.block<4, 1>(0, 0) =
            //         robot_state.Actual.LLeg.FullJacobian.block<6, 4>(0, 0).transpose() * wrench_net * k_left;
            //     robot_state.Target.LLeg.Joint_tau[4] += pd_velocity[0].getPDControlValue(0.0, 0.0, robot_state.Target.Torso.Torso_vel(0), robot_state.Actual.Torso.Torso_vel[0]) * k_left;
            //     robot_state.Target.LLeg.Joint_tau[5] += pd_velocity[1].getPDControlValue(0.0, 0.0, robot_state.Target.Torso.Torso_vel(1), robot_state.Actual.Torso.Torso_vel[1]) * k_left;

            //     robot_state.Target.RLeg.Joint_tau.block<4, 1>(0, 0) =
            //         robot_state.Actual.RLeg.FullJacobian.block<6, 4>(0, 0).transpose() * wrench_net * k_right;
            //     robot_state.Target.RLeg.Joint_tau[4] += pd_velocity[0].getPDControlValue(0.0, 0.0, robot_state.Target.Torso.Torso_vel(0), robot_state.Actual.Torso.Torso_vel[0]) * k_right;
            //     robot_state.Target.RLeg.Joint_tau[5] += pd_velocity[1].getPDControlValue(0.0, 0.0, robot_state.Target.Torso.Torso_vel(1), robot_state.Actual.Torso.Torso_vel[1]) * k_right;

            //     for (int i = 0; i < 6; ++i)
            //     {
            //         robot_state.Target.LLeg.Joint_tau(i) += pd_support[i].getPDControlValue(
            //             robot_state.Target.LLeg.Joint_pos(i), robot_state.Actual.LLeg.Joint_pos(i),
            //             robot_state.Target.LLeg.Joint_vel(i), robot_state.Actual.LLeg.Joint_vel(i));

            //         robot_state.Target.RLeg.Joint_tau(i) += pd_support[i].getPDControlValue(
            //             robot_state.Target.RLeg.Joint_pos(i), robot_state.Actual.RLeg.Joint_pos(i),
            //             robot_state.Target.RLeg.Joint_vel(i), robot_state.Actual.RLeg.Joint_vel(i));
            //     }
            // }

            // if (robot_state.Actual.ContactState == 0) // right support
            // {

            //     for (int i = 0; i < 6; ++i)
            //     {
            //         robot_state.Target.LLeg.Joint_tau(i) += pd_swing[i].getPDControlValue(
            //             robot_state.Target.LLeg.Joint_pos(i), robot_state.Actual.LLeg.Joint_pos(i),
            //             robot_state.Target.LLeg.Joint_vel(i), robot_state.Actual.LLeg.Joint_vel(i));

            //         robot_state.Target.RLeg.Joint_tau(i) += pd_swing[i].getPDControlValue(
            //             robot_state.Target.RLeg.Joint_pos(i), robot_state.Actual.RLeg.Joint_pos(i),
            //             robot_state.Target.RLeg.Joint_vel(i), robot_state.Actual.RLeg.Joint_vel(i));
            //     }
            // }
            // for (int i = 0; i < 6; ++i)
            // {
            //     robot_state.Target.LLeg.Joint_tau(i) += pd_swing[i].getPDControlValue(
            //         robot_state.Target.LLeg.Joint_pos(i), robot_state.Actual.LLeg.Joint_pos(i),
            //         robot_state.Target.LLeg.Joint_vel(i), robot_state.Actual.LLeg.Joint_vel(i));

            //     robot_state.Target.RLeg.Joint_tau(i) += pd_swing[i].getPDControlValue(
            //         robot_state.Target.RLeg.Joint_pos(i), robot_state.Actual.RLeg.Joint_pos(i),
            //         robot_state.Target.RLeg.Joint_vel(i), robot_state.Actual.RLeg.Joint_vel(i));
            // }
        }
        break;

        case rs_stand:
        {
            if (user_interface.traj_finish_flag == 0)
            {
                setGains(right, homeposZJTlegjointPDparameter);
                setGains(left, homeposZJTlegjointPDparameter);
            }
            else
            {
                robot_state.Target.RLeg.Joint_tau.setZero();
                robot_state.Target.LLeg.Joint_tau.setZero();

                const double target_height = utilityHLQ::bound<double>(
                    robot_state.Target.RLeg.CoM_pos(2), robot_state.Actual.Torso.Torso_pos(2) + 0.05, robot_state.Actual.Torso.Torso_pos(2) - 0.05);

                Eigen::Vector3d balance_torso_linear_F;
                for (int i = 0; i < 3; ++i)
                {
                    balance_torso_linear_F[i] = pd_com[i + 3].getPDControlValue(
                        robot_state.Target.RLeg.CoM_pos[i], robot_state.Actual.RLeg.CoM_pos[i],
                        0.0, robot_state.Actual.RLeg.CoM_vel[i]);
                }

                // lipm力的计算，主要计算前馈，z方向为mg，x方向为lip模型通过高度质量以及x位置确定，y同理
                double gravity_acc = 9.81;
                Eigen::Vector3d force_by_LIPM;
                force_by_LIPM << balance_torso_linear_F[0], balance_torso_linear_F[1], kRobotMass * gravity_acc + balance_torso_linear_F[2];

                auto &actual = robot_state.Actual;
                auto &target = robot_state.Target;

                wbctorque_cal.act_torsoAngle_input << actual.Torso.Torso_pos(0), actual.Torso.Torso_pos(1), actual.Torso.Torso_pos(2), actual.Torso.Torso_pos(3), actual.Torso.Torso_pos(4), 0.0;
                wbctorque_cal.act_torsoAngleV_input << actual.Torso.Torso_vel(0), actual.Torso.Torso_vel(1), actual.Torso.Torso_vel(2), actual.Torso.Torso_vel(3), actual.Torso.Torso_vel(4), actual.Torso.Torso_vel(5);
                wbctorque_cal.ref_torsoAngle_input.setZero();
                wbctorque_cal.ref_torsoAngle_input << 0.0, 0.0, 0.0, 0.20, 0.0, 0.0;
                wbctorque_cal.ref_torsoAngleV_input.setZero();

                wbctorque_cal.act_jointAngel_input << actual.RLeg.Joint_pos, actual.LLeg.Joint_pos;
                wbctorque_cal.act_jointAngelV_input << actual.RLeg.Joint_vel, actual.LLeg.Joint_vel;
                wbctorque_cal.ref_jointAngel_input << target.RLeg.Joint_pos, target.LLeg.Joint_pos;
                wbctorque_cal.ref_jointAngelV_input << target.RLeg.Joint_vel, target.LLeg.Joint_vel;

                Eigen::Vector3d com_feedback_control;
                for (int i = 0; i < 3; ++i)
                {
                    com_feedback_control[i] = pd_com[i].getPDControlValue(
                        robot_state.Target.RLeg.CoM_pos[i], robot_state.Actual.RLeg.CoM_pos[i],
                        0.0, robot_state.Actual.RLeg.CoM_vel[i]);
                }

                // CoM relative to the right support foot.
                wbctorque_cal.act_centriodPos_input = actual.RLeg.CoM_pos;
                wbctorque_cal.act_centriodVel_input = actual.RLeg.CoM_vel;
                wbctorque_cal.ref_centriodPos_input = robot_state.Target.RLeg.CoM_pos + com_feedback_control;
                wbctorque_cal.ref_centriodVel_input.setZero();
                wbctorque_cal.ref_centriodVel_input = 0.8 * com_feedback_control;

                // Foot end positions/velocities relative to the actual base.
                wbctorque_cal.act_footPos_input << actual.RLeg.Foot_end_pos, actual.LLeg.Foot_end_pos;
                wbctorque_cal.act_footVel_input << actual.RLeg.Foot_end_vel, actual.LLeg.Foot_end_vel;
                wbctorque_cal.ref_footPos_input << target.RLeg.Foot_end_pos, target.LLeg.Foot_end_pos;
                wbctorque_cal.ref_footVel_input.setZero();

                // Force is solved from dynamics for now.
                wbctorque_cal.ref_Forece_input.block<3, 1>(0, 0) = force_by_LIPM;
                wbctorque_cal.ref_Forece_input.block<3, 1>(3, 0).setZero();
                wbctorque_cal.calculate_wbc_torque();

                for (int k = 0; k < 6; ++k)
                {
                    target.RLeg.Joint_tau(k) = wbctorque_cal.tau_output(k);
                    target.LLeg.Joint_tau(k) = wbctorque_cal.tau_output(6 + k);
                }

                setGains(right, supportZJTlegPDparameter, 0.3);
                setGains(left, supportZJTlegPDparameter, 0.3);
            }
        }
        break;

        case rs_wait:
        default:
            setGains(right, fixedZJTlegjointPDparameter);
            setGains(left, fixedZJTlegjointPDparameter);
            break;
        }
        composeTorque(right, robot_state.Actual.RLeg);
        composeTorque(left, robot_state.Actual.LLeg);
    }

} // namespace zjt_pi
