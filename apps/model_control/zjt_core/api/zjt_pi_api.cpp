// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "api/zjt_pi_api.hpp"

#include "control/control_loop.hpp"
#include "api/data_record.hpp"

#include <cmath>
#include <vector>

namespace zjt_pi
{
    // 直通时历史权重为零，同时用本拍数据更新状态，避免重新进入 WALK/STAND 时使用旧值。
    static double filterWeight(const UserData &cmd, double weight)
    {
        const auto mode = cmd.user_interface.command;
        return (mode == rs_walk || mode == rs_stand) ? weight : 0.0;
    }

    static std::vector<double> gDataRecodeVecotr;
    static std::vector<double> gDataRecordBuffer;

    void ZjtPiApi::StateZjtPiRunning(UserData &user_cmd,
                                     controller::PIState &robot_state,
                                     UI::interface &ui_state)
    {
        fnGet_ZjtPi_DeviceData(user_cmd, robot_state);
        fnGet_ZjtPi_UserCommand(user_cmd, ui_state);
        ZJTwalkingLoop(ui_state, robot_state);
        fnSet_ZjtPi_ControlData(robot_state, user_cmd);
        if (record_csv_)
        {
            fnSet_ZjtPi_DataRecoder(robot_state, user_cmd);
        }
    }

    void ZjtPiApi::fnGet_ZjtPi_DeviceData(UserData &user_cmd,
                                          controller::PIState &robot_state)
    {
        auto &actual = robot_state.Actual;
        const double jointVelocityAlpha = filterWeight(user_cmd, kJointVelocityFilterAlpha);
        const double torsoGyroAlpha = filterWeight(user_cmd, kTorsoGyroFilterAlpha);
        const double torsoAccAlpha = filterWeight(user_cmd, kTorsoAccFilterAlpha);

        for (int i = 0; i < kJointNum; ++i)
        {
            actual.RLeg.Joint_pos(i) = user_cmd.leg_actual_joint_angle[RIGHT][i];
            actual.RLeg.Joint_vel(i) = joint_vel_right_filter_[i].lowpass(user_cmd.leg_actual_joint_velocity[RIGHT][i], jointVelocityAlpha);
            actual.RLeg.Joint_tau(i) = user_cmd.leg_actual_joint_torque[RIGHT][i];

            actual.LLeg.Joint_pos(i) = user_cmd.leg_actual_joint_angle[LEFT][i];
            actual.LLeg.Joint_vel(i) = joint_vel_left_filter_[i].lowpass(user_cmd.leg_actual_joint_velocity[LEFT][i], jointVelocityAlpha);
            actual.LLeg.Joint_tau(i) = user_cmd.leg_actual_joint_torque[LEFT][i];
        }

        actual.Torso.Torso_pos(0) = 0.0;
        actual.Torso.Torso_pos(1) = 0.0;
        actual.Torso.Torso_pos(2) = 0.0;
        actual.Torso.Torso_pos(3) = user_cmd.fRoll;
        actual.Torso.Torso_pos(4) = user_cmd.fPitch;
        actual.Torso.Torso_pos(5) = user_cmd.fYaw;

        actual.Torso.Torso_vel(0) = 0.0;
        actual.Torso.Torso_vel(1) = 0.0;
        actual.Torso.Torso_vel(2) = 0.0;
        actual.Torso.Torso_vel(3) = torso_gyro_filter_[0].lowpass(user_cmd.fWx, torsoGyroAlpha);
        actual.Torso.Torso_vel(4) = torso_gyro_filter_[1].lowpass(user_cmd.fWy, torsoGyroAlpha);
        actual.Torso.Torso_vel(5) = torso_gyro_filter_[2].lowpass(user_cmd.fWz, torsoGyroAlpha);

        actual.Torso.Torso_acc(0) = torso_acc_filter_[0].lowpass(user_cmd.fAx, torsoAccAlpha);
        actual.Torso.Torso_acc(1) = torso_acc_filter_[1].lowpass(user_cmd.fAy, torsoAccAlpha);
        actual.Torso.Torso_acc(2) = torso_acc_filter_[2].lowpass(user_cmd.fAz, torsoAccAlpha);
        actual.Torso.Torso_acc(3) = 0.0;
        actual.Torso.Torso_acc(4) = 0.0;
        actual.Torso.Torso_acc(5) = 0.0;
    }

    void ZjtPiApi::fnGet_ZjtPi_UserCommand(UserData &user_cmd,
                                           UI::interface &ui_state)
    {
        ui_state.nRobotState = user_cmd.user_interface.command;
        ui_state.nFlagProtect = 0;

        ui_state.ndesired_vx = user_cmd.user_interface.desired_vx;
        ui_state.ndesired_vy = user_cmd.user_interface.desired_vy;
        ui_state.ndesired_wz = user_cmd.user_interface.desired_wz;

        ui_state.ndesired_x = user_cmd.user_interface.desired_x;
        ui_state.ndesired_y = user_cmd.user_interface.desired_y;
        ui_state.ndesired_z = user_cmd.user_interface.desired_z;

        ui_state.ndesired_roll = user_cmd.user_interface.desired_roll;
        ui_state.ndesired_pitch = user_cmd.user_interface.desired_pitch;
        ui_state.ndesired_yaw = user_cmd.user_interface.desired_yaw;

        ui_state.ndesired_rfoot_x = user_cmd.user_interface.desired_rfoot_x;
        ui_state.ndesired_rfoot_y = user_cmd.user_interface.desired_rfoot_y;
        ui_state.ndesired_rfoot_z = user_cmd.user_interface.desired_rfoot_z;

        ui_state.ndesired_lfoot_x = user_cmd.user_interface.desired_lfoot_x;
        ui_state.ndesired_lfoot_y = user_cmd.user_interface.desired_lfoot_y;
        ui_state.ndesired_lfoot_z = user_cmd.user_interface.desired_lfoot_z;
    }

    void ZjtPiApi::fnSet_ZjtPi_ControlData(controller::PIState &robot_state,
                                           UserData &user_cmd)
    {
        auto &target = robot_state.Target;
        const double jointTorqueAlpha = filterWeight(user_cmd, kJointTorqueFilterAlpha);

        for (int i = 0; i < kJointNum; ++i)
        {
            double right_torque = target.RLeg.Joint_tau(i);
            if (std::isnan(right_torque))
                right_torque = 0.0;
            double left_torque = target.LLeg.Joint_tau(i);
            if (std::isnan(left_torque))
                left_torque = 0.0;
            user_cmd.leg_target_joint_angle[RIGHT][i] = target.RLeg.Joint_pos(i);
            user_cmd.leg_target_joint_velocity[RIGHT][i] = target.RLeg.Joint_vel(i);
            user_cmd.leg_target_joint_torque[RIGHT][i] = joint_torque_right_filter_[i].lowpass(right_torque, jointTorqueAlpha);

            user_cmd.leg_target_joint_angle[LEFT][i] = target.LLeg.Joint_pos(i);
            user_cmd.leg_target_joint_velocity[LEFT][i] = target.LLeg.Joint_vel(i);
            user_cmd.leg_target_joint_torque[LEFT][i] = joint_torque_left_filter_[i].lowpass(left_torque, jointTorqueAlpha);
        }
    }

    void ZjtPiApi::fnSet_ZjtPi_DataRecoder(controller::PIState &robot_state,
                                           UserData &user_cmd)
    {
        auto &actual = robot_state.Actual;
        auto &target = robot_state.Target;
        auto &ui = user_cmd.user_interface;

        // 每个周期先清空，再按固定顺序逐项写入。
        gDataRecodeVecotr.resize(181);
        int k = 0;

        // 上身：实际 / 参考，位置、速度、加速度
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = actual.Torso.Torso_pos(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = actual.Torso.Torso_vel(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = actual.Torso.Torso_acc(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = target.Torso.Torso_pos(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = target.Torso.Torso_vel(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = target.Torso.Torso_acc(i);

        // 右腿实际：位置、速度、加速度、力矩
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = actual.RLeg.Joint_pos(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = actual.RLeg.Joint_vel(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = actual.RLeg.Joint_acc(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = actual.RLeg.Joint_tau(i);

        // 右腿参考：位置、速度、加速度、力矩
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = target.RLeg.Joint_pos(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = target.RLeg.Joint_vel(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = target.RLeg.Joint_acc(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = target.RLeg.Joint_tau(i);

        // 左腿实际：位置、速度、加速度、力矩
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = actual.LLeg.Joint_pos(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = actual.LLeg.Joint_vel(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = actual.LLeg.Joint_acc(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = actual.LLeg.Joint_tau(i);

        // 左腿参考：位置、速度、加速度、力矩
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = target.LLeg.Joint_pos(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = target.LLeg.Joint_vel(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = target.LLeg.Joint_acc(i);
        for (int i = 0; i < 6; ++i)
            gDataRecodeVecotr[k++] = target.LLeg.Joint_tau(i);

        // 足端位置：实际/参考，右腿和左腿
        for (int i = 0; i < 3; ++i)
            gDataRecodeVecotr[k++] = actual.RLeg.Foot_end_pos(i);
        for (int i = 0; i < 3; ++i)
            gDataRecodeVecotr[k++] = target.RLeg.Foot_end_pos(i);
        for (int i = 0; i < 3; ++i)
            gDataRecodeVecotr[k++] = actual.LLeg.Foot_end_pos(i);
        for (int i = 0; i < 3; ++i)
            gDataRecodeVecotr[k++] = target.LLeg.Foot_end_pos(i);

        // 足端速度：实际/参考，右腿和左腿
        for (int i = 0; i < 3; ++i)
            gDataRecodeVecotr[k++] = actual.RLeg.Foot_end_vel(i);
        for (int i = 0; i < 3; ++i)
            gDataRecodeVecotr[k++] = target.RLeg.Foot_end_vel(i);
        for (int i = 0; i < 3; ++i)
            gDataRecodeVecotr[k++] = actual.LLeg.Foot_end_vel(i);
        for (int i = 0; i < 3; ++i)
            gDataRecodeVecotr[k++] = target.LLeg.Foot_end_vel(i);

        // 足端实际力：右腿、左腿
        for (int i = 0; i < 3; ++i)
            gDataRecodeVecotr[k++] = actual.RLeg.Foot_end_force(i);
        for (int i = 0; i < 3; ++i)
            gDataRecodeVecotr[k++] = actual.LLeg.Foot_end_force(i);

        // 触地标志和接触状态
        gDataRecodeVecotr[k++] = actual.RLeg.Foot_end_contact;
        gDataRecodeVecotr[k++] = actual.LLeg.Foot_end_contact;
        gDataRecodeVecotr[k++] = actual.ContactState;

        // 用户界面数据
        gDataRecodeVecotr[k++] = ui.command;
        gDataRecodeVecotr[k++] = ui.desired_vx;
        gDataRecodeVecotr[k++] = ui.desired_vy;
        gDataRecodeVecotr[k++] = ui.desired_wz;
        gDataRecodeVecotr[k++] = ui.desired_x;
        gDataRecodeVecotr[k++] = ui.desired_y;
        gDataRecodeVecotr[k++] = ui.desired_z;
        gDataRecodeVecotr[k++] = ui.desired_roll;
        gDataRecodeVecotr[k++] = ui.desired_pitch;
        gDataRecodeVecotr[k++] = ui.desired_yaw;
        gDataRecodeVecotr[k++] = ui.desired_rfoot_x;
        gDataRecodeVecotr[k++] = ui.desired_rfoot_y;
        gDataRecodeVecotr[k++] = ui.desired_rfoot_z;
        gDataRecodeVecotr[k++] = ui.desired_lfoot_x;
        gDataRecodeVecotr[k++] = ui.desired_lfoot_y;
        gDataRecodeVecotr[k++] = ui.desired_lfoot_z;

        // 控制周期只追加到内存，不在实时路径中写文件。
        gDataRecordBuffer.insert(gDataRecordBuffer.end(),
                                 gDataRecodeVecotr.begin(),
                                 gDataRecodeVecotr.end());
    }

    ZjtPiApi::~ZjtPiApi()
    {
        if (record_csv_ && !gDataRecordBuffer.empty())
        {
            writeControllerDataCsv(gDataRecordBuffer, csv_log_dir_);
        }
        gDataRecordBuffer.clear();
    }

} // namespace zjt_pi
