// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "control/trajectory/trajectory.hpp"

#include <algorithm>
#include <cmath>

#include "control/utilityHLQ/utilityHLQ.hpp"
#include "control/trajectory/StateEstimation/state_estimation.hpp"
#include "control/trajectory/FootPlacement/footplacement.hpp"

namespace zjt_pi
{

    // 每个关节的复位位姿：右腿 / 左腿（对称下蹲，严格位于 pi_12dof_release_v1 关节限位内）
    static const double gdInitJointAngle[2][6] = {
        {-0.45, 0.0, 0.0, 0.90, -0.45, 0.0},
        {-0.45, 0.0, 0.0, 0.90, -0.45, 0.0}};

    Trajectory::Trajectory(const std::string &urdf_path)
        : forward_kine_cal(urdf_path),
          inverse_kine_cal(urdf_path)
    {
        initJointStartTarget.resize(6, 2);
        initJointStartTarget.setZero();

        initJointMiddleTarget.resize(6, 2);
        initJointMiddleTarget.setZero();

        initJointEndTarget.resize(6, 2);
        initJointEndTarget.setZero();

        initJointInterpResult.resize(6, 3);
        initJointInterpResult.setZero();

        initWalkLengthStartTarget.resize(1, 2);
        initWalkLengthStartTarget.setZero();
        initWalkLengthMiddleTarget.resize(1, 2);
        initWalkLengthMiddleTarget.setZero();
        initWalkLengthEndTarget.resize(1, 2);
        initWalkLengthEndTarget.setZero();
        initWalkLengthInterpResult.resize(1, 3);
        initWalkLengthInterpResult.setZero();

        initFootXYStartTarget.resize(2, 2);
        initFootXYStartTarget.setZero();
        initFootXYMiddleTarget.resize(2, 2);
        initFootXYMiddleTarget.setZero();
        initFootXYEndTarget.resize(2, 2);
        initFootXYEndTarget.setZero();
        initFootXYInterpResult.resize(2, 3);
        initFootXYInterpResult.setZero();

        legstate_rightsupportflag = 1;
        legstate_leftsupportflag = 0;
    }

    void Trajectory::setControlPeriodTime(double period_sec)
    {
        control_period_ = period_sec;
        forward_kine_cal.setTimeStep(period_sec);
        inverse_kine_cal.setTimeStep(period_sec);
    }

    void Trajectory::beginWait()
    {
        wait_latched_ = false;
    }

    void Trajectory::beginReset()
    {
        sin_time = 0.0;
        reset_time_ = 0.0;
        reset_started_ = false;
    }

    void Trajectory::beginWalk()
    {
        walk_time_total_ = 0.0;
        walk_time_swing_ = 0.0;
        walk_yaw_initialized_ = false;
        walk_yaw_ref_ = 0.0;
        walk_foot_placement_.setZero();
        StateEstimation::resetEstimators();
        reset_foot_placement();
    }

    void Trajectory::beginWbcReset()
    {
        wbc_reset_time_ = 0.0;
        wbc_reset_started_ = false;
    }

    void Trajectory::waitRobotFixedPosition(controller::PIState &robot_state)
    {
        if (!wait_latched_)
        {
            robot_state.Target.RLeg.Joint_pos = robot_state.Actual.RLeg.Joint_pos;
            robot_state.Target.RLeg.Joint_vel.setZero();
            robot_state.Target.RLeg.Joint_acc.setZero();

            robot_state.Target.LLeg.Joint_pos = robot_state.Actual.LLeg.Joint_pos;
            robot_state.Target.LLeg.Joint_vel.setZero();
            robot_state.Target.LLeg.Joint_acc.setZero();
            wait_latched_ = true;
        }
    }
    void Trajectory::zjtSinTestPosition(controller::PIState &robot_state)
    {

        constexpr double kPi = 3.14;
        constexpr double frequency = 0.5; // [Hz]
        constexpr double amplitude[12] = {0.25, 0.0, 0.0, 0.5, 0.25, 0.0,
                                          0.25, 0.0, 0.0, 0.5, 0.25, 0.0};
        constexpr double bias[12] = {-0.5, 0.0, 0.0, 1.0, -0.5, 0.0,
                                     -0.5, 0.0, 0.0, 1.0, -0.5, 0.0};
        constexpr double phase[12] = {-3.14, 0, 0.0, 0, -3.14, 0.0,
                                      6.28, -0, 0.0, 3.14, 6.28, 0.0};

        const double omega = 2.0 * kPi * frequency;

        for (int i = 0; i < 6; ++i)
        {
            const double w = omega * sin_time + phase[i];
            const double q = bias[i] + amplitude[i] * std::sin(w);
            const double dq = amplitude[i] * omega * std::cos(w);
            const double ddq = -amplitude[i] * omega * omega * std::sin(w);

            robot_state.Target.RLeg.Joint_pos(i) = q;
            robot_state.Target.RLeg.Joint_vel(i) = dq;
            robot_state.Target.RLeg.Joint_acc(i) = ddq;
        }
        for (int i = 6; i < 12; ++i)
        {
            const double w = omega * sin_time + phase[i];
            const double q = bias[i] + amplitude[i] * std::sin(w);
            const double dq = amplitude[i] * omega * std::cos(w);
            const double ddq = -amplitude[i] * omega * omega * std::sin(w);

            robot_state.Target.LLeg.Joint_pos(i - 6) = q;
            robot_state.Target.LLeg.Joint_vel(i - 6) = dq;
            robot_state.Target.LLeg.Joint_acc(i - 6) = ddq;
        }

        sin_time += control_period_;
    }

    void Trajectory::initRobotHomePosition(controller::PIState &robot_state)
    {
        if (!reset_started_)
        {
            reset_time_ = 0.0;
            reset_started_ = true;

            for (int i = 0; i < 6; ++i)
            {
                initJointStartTarget(i, RIGHT) = robot_state.Actual.RLeg.Joint_pos(i);
                initJointStartTarget(i, LEFT) = robot_state.Actual.LLeg.Joint_pos(i);

                initJointEndTarget(i, RIGHT) = gdInitJointAngle[RIGHT][i];
                initJointEndTarget(i, LEFT) = gdInitJointAngle[LEFT][i];
            }
            initJointMiddleTarget =
                (initJointStartTarget + initJointEndTarget) / 2.0;
        }

        utilityHLQ::cubicSplineInterpolationMulti(
            initJointStartTarget, 0.0,
            initJointMiddleTarget, gdInitPosTime / 2.0,
            initJointEndTarget, gdInitPosTime,
            reset_time_, initJointInterpResult, RIGHT);

        robot_state.Target.RLeg.Joint_pos =
            initJointInterpResult.block(0, 0, 6, 1);
        robot_state.Target.RLeg.Joint_vel =
            initJointInterpResult.block(0, 1, 6, 1);
        robot_state.Target.RLeg.Joint_acc =
            initJointInterpResult.block(0, 2, 6, 1);

        utilityHLQ::cubicSplineInterpolationMulti(
            initJointStartTarget, 0.0,
            initJointMiddleTarget, gdInitPosTime / 2.0,
            initJointEndTarget, gdInitPosTime,
            reset_time_, initJointInterpResult, LEFT);

        robot_state.Target.LLeg.Joint_pos =
            initJointInterpResult.block(0, 0, 6, 1);
        robot_state.Target.LLeg.Joint_vel =
            initJointInterpResult.block(0, 1, 6, 1);
        robot_state.Target.LLeg.Joint_acc =
            initJointInterpResult.block(0, 2, 6, 1);

        reset_time_ += control_period_;
        if (reset_time_ > gdInitPosTime)
            reset_time_ = gdInitPosTime;
        legstate_rightsupportflag = 1;
        legstate_leftsupportflag = 0;
    }

    void Trajectory::zjtwalkpose(UI::interface &user_interface, controller::PIState &robot_state)
    {
        const double steptime = 0.32;

        const double artgaitcoeffi = 1;
        const double swinggaitcoeffi = 0.60;
        const double T = control_period_;

        Eigen::Vector3d standstate;
        Eigen::Vector3d toeoffstate;
        Eigen::Vector3d swingstate;
        Eigen::Vector3d touchstate;
        Eigen::Vector3d supportstate;

        double &dTimeTotal = walk_time_total_;
        double &dTimeSwing = walk_time_swing_;
        Eigen::Vector2d &foot_placement_calculation = walk_foot_placement_;

        robot_state.Target.Torso.Torso_vel(0) = user_interface.ndesired_vx;
        robot_state.Target.Torso.Torso_vel(1) = user_interface.ndesired_vy;
        robot_state.Target.Torso.Torso_vel(5) = user_interface.ndesired_yaw;

        robot_state.Target.Torso.Torso_pos(2) = 0.30; // 261103 躯干相对踝关节高度 (m)
        robot_state.Target.Torso.Torso_pos(3) = 0.0;  // roll
        robot_state.Target.Torso.Torso_pos(4) = 0.0;  // pitch
        if (!walk_yaw_initialized_)
        {
            walk_yaw_ref_ = robot_state.Actual.Torso.Torso_pos(5);
            walk_yaw_initialized_ = true;
        }
        walk_yaw_ref_ = std::atan2(std::sin(walk_yaw_ref_ + user_interface.ndesired_yaw * T),
                                   std::cos(walk_yaw_ref_ + user_interface.ndesired_yaw * T));
        robot_state.Target.Torso.Torso_pos(5) = walk_yaw_ref_; // heading lock + yaw rate integration

        //             x       y         z
        standstate = {0.0, 0.0, -robot_state.Target.Torso.Torso_pos(2)};
        toeoffstate = {-robot_state.Target.Torso.Torso_vel(0) * steptime / 2, -robot_state.Target.Torso.Torso_vel(1) * steptime / 2, -robot_state.Target.Torso.Torso_pos(2)};
        swingstate = {0.0, 0.0, -robot_state.Target.Torso.Torso_pos(2) + 0.05};
        touchstate = {robot_state.Target.Torso.Torso_vel(0) * steptime / 2, robot_state.Target.Torso.Torso_vel(1) * steptime / 2, -robot_state.Target.Torso.Torso_pos(2)};
        supportstate = {0.0, 0.0, -robot_state.Target.Torso.Torso_pos(2)};

        // 261103 足底半宽 0.030 m，落脚中心距中线至少 0.032 m。
        const Eigen::Vector2d stance_hipwidth(0.0, 0.035);
        const Eigen::Vector2d swing_hipwidth(0.0, 0.030);

        // 先根据时间切换相位，再用当前相位生成下一拍轨迹。
        // if (dTimeTotal > steptime)
        // {
        //     legstate_rightsupportflag = 1 - legstate_rightsupportflag;
        //     legstate_leftsupportflag = 1 - legstate_leftsupportflag;
        //     dTimeTotal = 0.0;
        //     stepnumber += 1;
        // }

        // if (legstate_rightsupportflag == 1)
        // {
        //     // set the start state, using the current state
        //     if (dTimeTotal < T)
        //     {
        //         // initWalkLengthStartTarget.block(0, 0, 1, 1) = touchstate.block<1, 1>(2, 0);
        //         // initWalkLengthStartTarget.block(0, 1, 1, 1) = toeoffstate.block<1, 1>(2, 0);
        //         // // set the end state
        //         // initWalkLengthEndTarget.block(0, 0, 1, 1) = toeoffstate.block<1, 1>(2, 0); // the end state of the right support is left touch
        //         // initWalkLengthEndTarget.block(0, 1, 1, 1) = touchstate.block<1, 1>(2, 0);  // and the left is being touch the ground
        //         // // set the middle state, half of the plus of start and end
        //         // initWalkLengthMiddleTarget.block(0, 0, 1, 1) = (initWalkLengthStartTarget.block(0, 0, 1, 1) + initWalkLengthEndTarget.block(0, 0, 1, 1)) / 2;
        //         // initWalkLengthMiddleTarget.block(0, 1, 1, 1) = swingstate.block<1, 1>(2, 0); // left swing
        //     }
        //     // initFootXYStartTarget.block(0, 0, 2, 1) = touchstate.block<2, 1>(0, 0);
        //     // initFootXYStartTarget.block(0, 1, 2, 1) = toeoffstate.block<2, 1>(0, 0);
        //     // // set the end state
        //     // initFootXYEndTarget.block(0, 0, 2, 1) = toeoffstate.block<2, 1>(0, 0); // the end state of the right support is left touch
        //     // initFootXYEndTarget.block(0, 1, 2, 1) = touchstate.block<2, 1>(0, 0);  // and the left is being touch the ground
        //     // // set the middle state, half of the plus of start and end
        //     // initFootXYMiddleTarget.block(0, 0, 2, 1) = (initFootXYStartTarget.block(0, 0, 2, 1) + initFootXYEndTarget.block(0, 0, 2, 1)) / 2;
        //     // initFootXYMiddleTarget.block(0, 1, 2, 1) = swingstate.block<2, 1>(0, 0); // left swing
        //     if (dTimeTotal <= steptime)
        //     {
        //         // utilityHLQ::cubicSplineInterpolationMulti(initWalkLengthStartTarget, 0.0, initWalkLengthMiddleTarget, artgaitcoeffi * steptime / 2, initWalkLengthEndTarget, steptime, dTimeTotal, initWalkLengthInterpResult, RIGHT); // �ұ߲�ֵ
        //         // robot_state.Target.RLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 0, 1, 1);
        //         // robot_state.Target.RLeg.Foot_end_vel.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 1, 1, 1);
        //         // robot_state.Target.RLeg.Foot_end_acc.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 2, 1, 1);
        //         // utilityHLQ::cubicSplineInterpolationMulti(initWalkLengthStartTarget, 0.0, initWalkLengthMiddleTarget, artgaitcoeffi * steptime / 2, initWalkLengthEndTarget, steptime, dTimeTotal, initWalkLengthInterpResult, LEFT); // ��߲��?
        //         // robot_state.Target.LLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 0, 1, 1);
        //         // robot_state.Target.LLeg.Foot_end_vel.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 1, 1, 1);
        //         // robot_state.Target.LLeg.Foot_end_acc.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 2, 1, 1);

        //         // utilityHLQ::cubicSplineInterpolationMulti(initFootXYStartTarget, 0.0, initFootXYMiddleTarget, artgaitcoeffi * steptime / 2, initFootXYEndTarget, steptime, dTimeTotal, initFootXYInterpResult, RIGHT); // �ұ߲�ֵ
        //         // robot_state.Target.RLeg.Foot_end_pos.block<2, 1>(0, 0) = initFootXYInterpResult.block(0, 0, 2, 1) - hipwidth;
        //         // robot_state.Target.RLeg.Foot_end_vel.block<2, 1>(0, 0) = initFootXYInterpResult.block(0, 1, 2, 1);
        //         // robot_state.Target.RLeg.Foot_end_acc.block<2, 1>(0, 0) = initFootXYInterpResult.block(0, 2, 2, 1);
        //         // utilityHLQ::cubicSplineInterpolationMulti(initFootXYStartTarget, 0.0, initFootXYMiddleTarget, artgaitcoeffi * steptime / 2, initFootXYEndTarget, steptime, dTimeTotal, initFootXYInterpResult, LEFT); // ��߲��?
        //         // robot_state.Target.LLeg.Foot_end_pos.block<2, 1>(0, 0) = initFootXYInterpResult.block(0, 0, 2, 1) + hipwidth;
        //         // robot_state.Target.LLeg.Foot_end_vel.block<2, 1>(0, 0) = initFootXYInterpResult.block(0, 1, 2, 1);
        //         // robot_state.Target.LLeg.Foot_end_acc.block<2, 1>(0, 0) = initFootXYInterpResult.block(0, 2, 2, 1);
        //         dTimeTotal += T;
        //     }
        // }
        // /*左腿�?�?*/
        // if (legstate_leftsupportflag == 1)
        // {
        //     // set the start state, using the current state
        //     if (dTimeTotal < T)
        //     {
        //         // initWalkLengthStartTarget.block(0, 0, 1, 1) = toeoffstate.block<1, 1>(2, 0);
        //         // initWalkLengthStartTarget.block(0, 1, 1, 1) = touchstate.block<1, 1>(2, 0);
        //         // // set the end state
        //         // initWalkLengthEndTarget.block(0, 0, 1, 1) = touchstate.block<1, 1>(2, 0);  // the end state of the left support is right touch
        //         // initWalkLengthEndTarget.block(0, 1, 1, 1) = toeoffstate.block<1, 1>(2, 0); // and the left is being touch the ground
        //         // // set the middle state, half of the plus of start and end
        //         // initWalkLengthMiddleTarget.block(0, 0, 1, 1) = swingstate.block<1, 1>(2, 0); // right support
        //         // initWalkLengthMiddleTarget.block(0, 1, 1, 1) = (initWalkLengthStartTarget.block(0, 1, 1, 1) + initWalkLengthEndTarget.block(0, 1, 1, 1)) / 2;
        //     }
        //     // initFootXYStartTarget.block(0, 0, 2, 1) = toeoffstate.block<2, 1>(0, 0);
        //     // initFootXYStartTarget.block(0, 1, 2, 1) = touchstate.block<2, 1>(0, 0);
        //     // // set the end state
        //     // initFootXYEndTarget.block(0, 0, 2, 1) = touchstate.block<2, 1>(0, 0);  // the end state of the left support is right touch
        //     // initFootXYEndTarget.block(0, 1, 2, 1) = toeoffstate.block<2, 1>(0, 0); // and the left is being touch the ground
        //     // // set the middle state, half of the plus of start and end
        //     // initFootXYMiddleTarget.block(0, 0, 2, 1) = swingstate.block<2, 1>(0, 0); // right support
        //     // initFootXYMiddleTarget.block(0, 1, 2, 1) = (initFootXYStartTarget.block(0, 1, 2, 1) + initFootXYEndTarget.block(0, 1, 2, 1)) / 2;
        //     if (dTimeTotal <= steptime)
        //     {
        //         // utilityHLQ::cubicSplineInterpolationMulti(initWalkLengthStartTarget, 0.0, initWalkLengthMiddleTarget, artgaitcoeffi * steptime / 2, initWalkLengthEndTarget, steptime, dTimeTotal, initWalkLengthInterpResult, RIGHT); // �ұ߲�ֵ
        //         // robot_state.Target.RLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 0, 1, 1);
        //         // robot_state.Target.RLeg.Foot_end_vel.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 1, 1, 1);
        //         // robot_state.Target.RLeg.Foot_end_acc.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 2, 1, 1);
        //         // utilityHLQ::cubicSplineInterpolationMulti(initWalkLengthStartTarget, 0.0, initWalkLengthMiddleTarget, artgaitcoeffi * steptime / 2, initWalkLengthEndTarget, steptime, dTimeTotal, initWalkLengthInterpResult, LEFT); // ��߲��?
        //         // robot_state.Target.LLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 0, 1, 1);
        //         // robot_state.Target.LLeg.Foot_end_vel.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 1, 1, 1);
        //         // robot_state.Target.LLeg.Foot_end_acc.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 2, 1, 1);

        //         // utilityHLQ::cubicSplineInterpolationMulti(initFootXYStartTarget, 0.0, initFootXYMiddleTarget, artgaitcoeffi * steptime / 2, initFootXYEndTarget, steptime, dTimeTotal, initFootXYInterpResult, RIGHT); // �ұ߲�ֵ
        //         // robot_state.Target.RLeg.Foot_end_pos.block<2, 1>(0, 0) = initFootXYInterpResult.block(0, 0, 2, 1) - hipwidth;
        //         // robot_state.Target.RLeg.Foot_end_vel.block<2, 1>(0, 0) = initFootXYInterpResult.block(0, 1, 2, 1);
        //         // robot_state.Target.RLeg.Foot_end_acc.block<2, 1>(0, 0) = initFootXYInterpResult.block(0, 2, 2, 1);
        //         // utilityHLQ::cubicSplineInterpolationMulti(initFootXYStartTarget, 0.0, initFootXYMiddleTarget, artgaitcoeffi * steptime / 2, initFootXYEndTarget, steptime, dTimeTotal, initFootXYInterpResult, LEFT); // ��߲��?
        //         // robot_state.Target.LLeg.Foot_end_pos.block<2, 1>(0, 0) = initFootXYInterpResult.block(0, 0, 2, 1) + hipwidth;
        //         // robot_state.Target.LLeg.Foot_end_vel.block<2, 1>(0, 0) = initFootXYInterpResult.block(0, 1, 2, 1);
        //         // robot_state.Target.LLeg.Foot_end_acc.block<2, 1>(0, 0) = initFootXYInterpResult.block(0, 2, 2, 1);
        //         dTimeTotal += T;
        //     }
        // }

        // 正向：Actual 关节 -> 实际脚位置 / 雅可比
        for (int i = 0; i < 6; ++i)
        {
            forward_kine_cal.jointAngel_input(i) =
                robot_state.Actual.RLeg.Joint_pos(i);
            forward_kine_cal.jointAngel_input(6 + i) =
                robot_state.Actual.LLeg.Joint_pos(i);
            forward_kine_cal.jointAngelV_input(i) =
                robot_state.Actual.RLeg.Joint_vel(i);
            forward_kine_cal.jointAngelV_input(6 + i) =
                robot_state.Actual.LLeg.Joint_vel(i);
        }
        forward_kine_cal.torso_input << robot_state.Actual.Torso.Torso_pos(3),
            robot_state.Actual.Torso.Torso_pos(4),
            robot_state.Actual.Torso.Torso_pos(5);
        forward_kine_cal.calculate_forward_kinematics(false);

        robot_state.Actual.RLeg.Foot_end_pos =
            forward_kine_cal.footState_output.block<3, 1>(0, 0);
        robot_state.Actual.LLeg.Foot_end_pos =
            forward_kine_cal.footState_output.block<3, 1>(3, 0);
        robot_state.Actual.RLeg.Foot_frame_pos =
            forward_kine_cal.footFramePos_output.block<3, 1>(0, 0);
        robot_state.Actual.LLeg.Foot_frame_pos =
            forward_kine_cal.footFramePos_output.block<3, 1>(3, 0);
        robot_state.Actual.RLeg.Foot_end_vel =
            forward_kine_cal.footStateV_output.block<3, 1>(0, 0);
        robot_state.Actual.LLeg.Foot_end_vel =
            forward_kine_cal.footStateV_output.block<3, 1>(3, 0);
        robot_state.Actual.RLeg.linkJacobian =
            forward_kine_cal.linkJacobian_right_output;
        robot_state.Actual.LLeg.linkJacobian =
            forward_kine_cal.linkJacobian_left_output;

        robot_state.Actual.RLeg.FullJacobian =
            forward_kine_cal.FullJacobian_right_output;
        robot_state.Actual.LLeg.FullJacobian =
            forward_kine_cal.FullJacobian_left_output;
        bool switch_flag = false;

        StateEstimation::contactDetective(robot_state, control_period_,
                                          dTimeTotal, steptime, switch_flag);
        const int contact_state = robot_state.Actual.ContactState;

        if (contact_state == 1) // right support
        {

            robot_state.Target.Torso.Torso_vel(1) = user_interface.ndesired_vy + 0.0;
        }
        if (contact_state == 2) // right support
        {
            robot_state.Target.Torso.Torso_vel(1) = user_interface.ndesired_vy - 0.0;
        }
        StateEstimation::velocityEstimator(robot_state, control_period_);

        const double swing_time = steptime;
        if (switch_flag)
        {
            dTimeSwing = 0;
        }
        if (dTimeSwing <= swing_time)
        {
            // 摆动过程中每拍都用当前状态和剩余时间预测落地时 DCM；
            // 到达摆动终点后保持该落脚点，不再随支撑相继续变化。
            foot_placement_calculation = foot_placement_lip(robot_state, dTimeSwing, swing_time, control_period_);
        }
        touchstate[0] = foot_placement_calculation[0];
        touchstate[1] = foot_placement_calculation[1];

        // foot_placement_calculation = foot_placement_pd(robot_state);
        // /*footplacement need to be modified*/
        // touchstate[0] += foot_placement_calculation[0];
        // touchstate[1] += foot_placement_calculation[1];
        robot_state.DCM_pos.head<2>() = foot_placement_calculation;
        robot_state.DCM_pos(2) = 0.0;

        // std::cout << "\n"
        //           << "dTimeSwing:" << "\n"
        //           << dTimeSwing << "\n"
        //           << std::endl;

        if (contact_state == 1) // right support
        {
            if (dTimeSwing < T)
            {
                initFootXYStartTarget.block(0, 0, 2, 1) = robot_state.Actual.RLeg.Foot_end_pos.block(0, 0, 2, 1);
                initFootXYStartTarget.block(0, 1, 2, 1) = robot_state.Actual.LLeg.Foot_end_pos.block(0, 0, 2, 1);

                initWalkLengthStartTarget.block(0, 0, 1, 1) = touchstate.block<1, 1>(2, 0);
                initWalkLengthStartTarget.block(0, 1, 1, 1) = toeoffstate.block<1, 1>(2, 0);
                // set the end state
                initWalkLengthEndTarget.block(0, 0, 1, 1) = toeoffstate.block<1, 1>(2, 0); // the end state of the right support is left touch
                initWalkLengthEndTarget.block(0, 1, 1, 1) = touchstate.block<1, 1>(2, 0);  // and the left is being touch the ground
                // set the middle state, half of the plus of start and end
                initWalkLengthMiddleTarget.block(0, 0, 1, 1) = (initWalkLengthStartTarget.block(0, 0, 1, 1) + initWalkLengthEndTarget.block(0, 0, 1, 1)) / 2;
                initWalkLengthMiddleTarget.block(0, 1, 1, 1) = swingstate.block<1, 1>(2, 0); // left swing
            }

            initFootXYEndTarget.block(0, 0, 2, 1) = toeoffstate.block(0, 0, 2, 1) - stance_hipwidth;
            initFootXYEndTarget.block(0, 1, 2, 1) = touchstate.block(0, 0, 2, 1) + swing_hipwidth;
            // 约束左摆动脚侧向落脚范围，保持与右腿对称且避免顶死 hip_roll 限位或双脚碰撞
            initFootXYEndTarget(1, 1) = std::clamp(initFootXYEndTarget(1, 1), 0.032, 0.155);

            initFootXYMiddleTarget.block(0, 0, 2, 1) = (initFootXYStartTarget.block(0, 0, 2, 1) + initFootXYEndTarget.block(0, 0, 2, 1)) / 2.0;
            initFootXYMiddleTarget.block(0, 1, 2, 1) = (initFootXYStartTarget.block(0, 1, 2, 1) + initFootXYEndTarget.block(0, 1, 2, 1)) / 2.0;

            if (dTimeSwing <= swinggaitcoeffi * swing_time)
            {
                utilityHLQ::cubicSplineInterpolationMulti(initFootXYStartTarget, 0.0, initFootXYMiddleTarget, artgaitcoeffi * swing_time / 2, initFootXYEndTarget, swing_time, dTimeSwing, initFootXYInterpResult, RIGHT);
                robot_state.Target.RLeg.Foot_end_pos.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 0, 2, 1);
                robot_state.Target.RLeg.Foot_end_vel.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 1, 2, 1);
                robot_state.Target.RLeg.Foot_end_acc.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 2, 2, 1);

                utilityHLQ::cubicSplineInterpolationMulti(initFootXYStartTarget, 0.0, initFootXYMiddleTarget, swinggaitcoeffi * artgaitcoeffi * swing_time / 2, initFootXYEndTarget, swinggaitcoeffi * swing_time, dTimeSwing, initFootXYInterpResult, LEFT);
                robot_state.Target.LLeg.Foot_end_pos.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 0, 2, 1);
                robot_state.Target.LLeg.Foot_end_vel.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 1, 2, 1);
                robot_state.Target.LLeg.Foot_end_acc.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 2, 2, 1);

                utilityHLQ::cubicSplineInterpolationMulti(initWalkLengthStartTarget, 0.0, initWalkLengthMiddleTarget, artgaitcoeffi * swing_time / 2, initWalkLengthEndTarget, swing_time, dTimeSwing, initWalkLengthInterpResult, RIGHT); // �ұ߲�ֵ
                robot_state.Target.RLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 0, 1, 1);
                robot_state.Target.RLeg.Foot_end_vel.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 1, 1, 1);
                robot_state.Target.RLeg.Foot_end_acc.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 2, 1, 1);
                utilityHLQ::cubicSplineInterpolationMulti(initWalkLengthStartTarget, 0.0, initWalkLengthMiddleTarget, artgaitcoeffi * swing_time / 2, initWalkLengthEndTarget, swing_time, dTimeSwing, initWalkLengthInterpResult, LEFT); // ��߲��?
                robot_state.Target.LLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 0, 1, 1);
                robot_state.Target.LLeg.Foot_end_vel.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 1, 1, 1);
                robot_state.Target.LLeg.Foot_end_acc.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 2, 1, 1);

                // dTimeSwing += T;
            }
            else if (dTimeSwing <= swing_time)
            {

                robot_state.Target.LLeg.Foot_end_pos.block(0, 0, 2, 1) = initFootXYEndTarget.block(0, 1, 2, 1);
                robot_state.Target.LLeg.Foot_end_vel.block(0, 0, 2, 1).setZero();
                robot_state.Target.LLeg.Foot_end_acc.block(0, 0, 2, 1).setZero();

                utilityHLQ::cubicSplineInterpolationMulti(initFootXYStartTarget, 0.0, initFootXYMiddleTarget, artgaitcoeffi * swing_time / 2, initFootXYEndTarget, swing_time, dTimeSwing, initFootXYInterpResult, RIGHT);
                robot_state.Target.RLeg.Foot_end_pos.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 0, 2, 1);
                robot_state.Target.RLeg.Foot_end_vel.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 1, 2, 1);
                robot_state.Target.RLeg.Foot_end_acc.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 2, 2, 1);
                utilityHLQ::cubicSplineInterpolationMulti(initWalkLengthStartTarget, 0.0, initWalkLengthMiddleTarget, artgaitcoeffi * swing_time / 2, initWalkLengthEndTarget, swing_time, dTimeSwing, initWalkLengthInterpResult, RIGHT); // �ұ߲�ֵ
                robot_state.Target.RLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 0, 1, 1);
                robot_state.Target.RLeg.Foot_end_vel.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 1, 1, 1);
                robot_state.Target.RLeg.Foot_end_acc.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 2, 1, 1);
                utilityHLQ::cubicSplineInterpolationMulti(initWalkLengthStartTarget, 0.0, initWalkLengthMiddleTarget, artgaitcoeffi * swing_time / 2, initWalkLengthEndTarget, swing_time, dTimeSwing, initWalkLengthInterpResult, LEFT); // ��߲��?
                robot_state.Target.LLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 0, 1, 1);
                robot_state.Target.LLeg.Foot_end_vel.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 1, 1, 1);
                robot_state.Target.LLeg.Foot_end_acc.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 2, 1, 1);
                // dTimeSwing += T;
            }
            else
            {
                robot_state.Target.RLeg.Foot_end_pos.block(0, 0, 2, 1) = initFootXYEndTarget.block(0, 0, 2, 1);
                robot_state.Target.RLeg.Foot_end_vel.block(0, 0, 2, 1).setZero();
                robot_state.Target.RLeg.Foot_end_acc.block(0, 0, 2, 1).setZero();

                robot_state.Target.LLeg.Foot_end_pos.block(0, 0, 2, 1) = initFootXYEndTarget.block(0, 1, 2, 1);
                robot_state.Target.LLeg.Foot_end_vel.block(0, 0, 2, 1).setZero();
                robot_state.Target.LLeg.Foot_end_acc.block(0, 0, 2, 1).setZero();
                robot_state.Target.RLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthEndTarget.block(0, 0, 1, 1);
                robot_state.Target.RLeg.Foot_end_vel.block<1, 1>(2, 0).setZero();
                robot_state.Target.RLeg.Foot_end_acc.block<1, 1>(2, 0).setZero();

                robot_state.Target.LLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthEndTarget.block(0, 1, 1, 1);
                robot_state.Target.LLeg.Foot_end_vel.block<1, 1>(2, 0).setZero();
                robot_state.Target.LLeg.Foot_end_acc.block<1, 1>(2, 0).setZero();
            }
        }

        if (contact_state == 2) // left support
        {
            if (dTimeSwing < T)
            {
                initFootXYStartTarget.block(0, 0, 2, 1) = robot_state.Actual.RLeg.Foot_end_pos.block(0, 0, 2, 1);
                initFootXYStartTarget.block(0, 1, 2, 1) = robot_state.Actual.LLeg.Foot_end_pos.block(0, 0, 2, 1);
                initWalkLengthStartTarget.block(0, 0, 1, 1) = toeoffstate.block<1, 1>(2, 0);
                initWalkLengthStartTarget.block(0, 1, 1, 1) = touchstate.block<1, 1>(2, 0);
                // set the end state
                initWalkLengthEndTarget.block(0, 0, 1, 1) = touchstate.block<1, 1>(2, 0);  // the end state of the left support is right touch
                initWalkLengthEndTarget.block(0, 1, 1, 1) = toeoffstate.block<1, 1>(2, 0); // and the left is being touch the ground
                // set the middle state, half of the plus of start and end
                initWalkLengthMiddleTarget.block(0, 0, 1, 1) = swingstate.block<1, 1>(2, 0); // right support
                initWalkLengthMiddleTarget.block(0, 1, 1, 1) = (initWalkLengthStartTarget.block(0, 1, 1, 1) + initWalkLengthEndTarget.block(0, 1, 1, 1)) / 2;
            }

            initFootXYEndTarget.block(0, 0, 2, 1) = touchstate.block(0, 0, 2, 1) - swing_hipwidth;
            initFootXYEndTarget.block(0, 1, 2, 1) = toeoffstate.block(0, 0, 2, 1) + stance_hipwidth;
            // 约束右摆动脚侧向落脚范围，保持与左腿对称且避免顶死 hip_roll 限位或双脚碰撞
            initFootXYEndTarget(1, 0) = std::clamp(initFootXYEndTarget(1, 0), -0.155, -0.032);

            initFootXYMiddleTarget.block(0, 0, 2, 1) = (initFootXYStartTarget.block(0, 0, 2, 1) + initFootXYEndTarget.block(0, 0, 2, 1)) / 2.0;
            initFootXYMiddleTarget.block(0, 1, 2, 1) = (initFootXYStartTarget.block(0, 1, 2, 1) + initFootXYEndTarget.block(0, 1, 2, 1)) / 2.0;

            if (dTimeSwing <= swinggaitcoeffi * swing_time)
            {
                utilityHLQ::cubicSplineInterpolationMulti(initFootXYStartTarget, 0.0, initFootXYMiddleTarget, swinggaitcoeffi * artgaitcoeffi * swing_time / 2, initFootXYEndTarget, swinggaitcoeffi * swing_time, dTimeSwing, initFootXYInterpResult, RIGHT);
                robot_state.Target.RLeg.Foot_end_pos.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 0, 2, 1);
                robot_state.Target.RLeg.Foot_end_vel.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 1, 2, 1);
                robot_state.Target.RLeg.Foot_end_acc.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 2, 2, 1);

                utilityHLQ::cubicSplineInterpolationMulti(initFootXYStartTarget, 0.0, initFootXYMiddleTarget, artgaitcoeffi * swing_time / 2, initFootXYEndTarget, swing_time, dTimeSwing, initFootXYInterpResult, LEFT);
                robot_state.Target.LLeg.Foot_end_pos.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 0, 2, 1);
                robot_state.Target.LLeg.Foot_end_vel.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 1, 2, 1);
                robot_state.Target.LLeg.Foot_end_acc.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 2, 2, 1);

                utilityHLQ::cubicSplineInterpolationMulti(initWalkLengthStartTarget, 0.0, initWalkLengthMiddleTarget, artgaitcoeffi * swing_time / 2, initWalkLengthEndTarget, swing_time, dTimeSwing, initWalkLengthInterpResult, RIGHT); // �ұ߲�ֵ
                robot_state.Target.RLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 0, 1, 1);
                robot_state.Target.RLeg.Foot_end_vel.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 1, 1, 1);
                robot_state.Target.RLeg.Foot_end_acc.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 2, 1, 1);
                utilityHLQ::cubicSplineInterpolationMulti(initWalkLengthStartTarget, 0.0, initWalkLengthMiddleTarget, artgaitcoeffi * swing_time / 2, initWalkLengthEndTarget, swing_time, dTimeSwing, initWalkLengthInterpResult, LEFT); // ��߲��?
                robot_state.Target.LLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 0, 1, 1);
                robot_state.Target.LLeg.Foot_end_vel.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 1, 1, 1);
                robot_state.Target.LLeg.Foot_end_acc.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 2, 1, 1);

                // dTimeSwing += T;
            }
            else if (dTimeSwing <= swing_time)
            {
                robot_state.Target.RLeg.Foot_end_pos.block(0, 0, 2, 1) = initFootXYEndTarget.block(0, 0, 2, 1);
                robot_state.Target.RLeg.Foot_end_vel.block(0, 0, 2, 1).setZero();
                robot_state.Target.RLeg.Foot_end_acc.block(0, 0, 2, 1).setZero();

                utilityHLQ::cubicSplineInterpolationMulti(initFootXYStartTarget, 0.0, initFootXYMiddleTarget, artgaitcoeffi * swing_time / 2, initFootXYEndTarget, swing_time, dTimeSwing, initFootXYInterpResult, LEFT);
                robot_state.Target.LLeg.Foot_end_pos.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 0, 2, 1);
                robot_state.Target.LLeg.Foot_end_vel.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 1, 2, 1);
                robot_state.Target.LLeg.Foot_end_acc.block(0, 0, 2, 1) = initFootXYInterpResult.block(0, 2, 2, 1);

                utilityHLQ::cubicSplineInterpolationMulti(initWalkLengthStartTarget, 0.0, initWalkLengthMiddleTarget, artgaitcoeffi * swing_time / 2, initWalkLengthEndTarget, swing_time, dTimeSwing, initWalkLengthInterpResult, RIGHT); // �ұ߲�ֵ
                robot_state.Target.RLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 0, 1, 1);
                robot_state.Target.RLeg.Foot_end_vel.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 1, 1, 1);
                robot_state.Target.RLeg.Foot_end_acc.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 2, 1, 1);
                utilityHLQ::cubicSplineInterpolationMulti(initWalkLengthStartTarget, 0.0, initWalkLengthMiddleTarget, artgaitcoeffi * swing_time / 2, initWalkLengthEndTarget, swing_time, dTimeSwing, initWalkLengthInterpResult, LEFT); // ��߲��?
                robot_state.Target.LLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 0, 1, 1);
                robot_state.Target.LLeg.Foot_end_vel.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 1, 1, 1);
                robot_state.Target.LLeg.Foot_end_acc.block<1, 1>(2, 0) = initWalkLengthInterpResult.block(0, 2, 1, 1);
                // dTimeSwing += T;
            }
            else
            {
                robot_state.Target.RLeg.Foot_end_pos.block(0, 0, 2, 1) = initFootXYEndTarget.block(0, 0, 2, 1);
                robot_state.Target.RLeg.Foot_end_vel.block(0, 0, 2, 1).setZero();
                robot_state.Target.RLeg.Foot_end_acc.block(0, 0, 2, 1).setZero();

                robot_state.Target.LLeg.Foot_end_pos.block(0, 0, 2, 1) = initFootXYEndTarget.block(0, 1, 2, 1);
                robot_state.Target.LLeg.Foot_end_vel.block(0, 0, 2, 1).setZero();
                robot_state.Target.LLeg.Foot_end_acc.block(0, 0, 2, 1).setZero();
                robot_state.Target.RLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthEndTarget.block(0, 0, 1, 1);
                robot_state.Target.RLeg.Foot_end_vel.block<1, 1>(2, 0).setZero();
                robot_state.Target.RLeg.Foot_end_acc.block<1, 1>(2, 0).setZero();

                robot_state.Target.LLeg.Foot_end_pos.block<1, 1>(2, 0) = initWalkLengthEndTarget.block(0, 1, 1, 1);
                robot_state.Target.LLeg.Foot_end_vel.block<1, 1>(2, 0).setZero();
                robot_state.Target.LLeg.Foot_end_acc.block<1, 1>(2, 0).setZero();
            }
        }
        dTimeSwing += T;

        for (int i = 0; i < 6; ++i)
        {
            inverse_kine_cal.jointAngel_input(i) =
                robot_state.Target.RLeg.Joint_pos(i);
            inverse_kine_cal.jointAngel_input(6 + i) =
                robot_state.Target.LLeg.Joint_pos(i);
            inverse_kine_cal.jointAngelV_input(i) =
                robot_state.Target.RLeg.Joint_vel(i);
            inverse_kine_cal.jointAngelV_input(6 + i) =
                robot_state.Target.LLeg.Joint_vel(i);
        }

        inverse_kine_cal.footState_input << robot_state.Target.RLeg.Foot_end_pos,
            robot_state.Target.LLeg.Foot_end_pos;

        inverse_kine_cal.footStateV_input
            << robot_state.Target.RLeg.Foot_end_vel,
            robot_state.Target.LLeg.Foot_end_vel;
        inverse_kine_cal.torso_input << robot_state.Actual.Torso.Torso_pos(3),
            robot_state.Actual.Torso.Torso_pos(4),
            robot_state.Actual.Torso.Torso_pos(5);
        inverse_kine_cal.calculate_inverse_kinematics(false);

        robot_state.Target.RLeg.Joint_pos =
            inverse_kine_cal.jointAngel_output.block<6, 1>(0, 0);
        robot_state.Target.LLeg.Joint_pos =
            inverse_kine_cal.jointAngel_output.block<6, 1>(6, 0);
        robot_state.Target.RLeg.Joint_vel =
            inverse_kine_cal.jointAngelV_output.block<6, 1>(0, 0);
        robot_state.Target.LLeg.Joint_vel =
            inverse_kine_cal.jointAngelV_output.block<6, 1>(6, 0);
    }

    void Trajectory::initRobotwbcPosition(UI::interface &user_interface, controller::PIState &robot_state)
    {
        // Two-stage smooth entry into single-support WBC:
        // Stage 1 (0..0.5s): settle cleanly onto symmetric double-support squat (handles WALK -> STAND safely).
        // Stage 2 (0.5..1.6s): shift CoM over the right sole with moderate roll (~11°, r_ankle_roll ~-17° well inside ±23° limit),
        // then hand off to closed-loop WBC (zjtwbcpose).
        static const double gdwbcShiftAngle[2][6] = {
            {-0.55,  0.10, 0.0, 1.10, -0.55, -0.28},
            {-0.22,  0.10, 0.0, 0.44, -0.22, -0.28}};
        const double tSettle = 0.5; // [s]
        const double tShift = 1.1;  // [s]
        const double tTotal = tSettle + tShift;

        if (!wbc_reset_started_)
        {
            for (int i = 0; i < 6; ++i)
            {
                initJointStartTarget(i, RIGHT) = robot_state.Actual.RLeg.Joint_pos(i);
                initJointStartTarget(i, LEFT) = robot_state.Actual.LLeg.Joint_pos(i);

                initJointMiddleTarget(i, RIGHT) = gdInitJointAngle[RIGHT][i];
                initJointMiddleTarget(i, LEFT) = gdInitJointAngle[LEFT][i];

                initJointEndTarget(i, RIGHT) = gdwbcShiftAngle[RIGHT][i];
                initJointEndTarget(i, LEFT) = gdwbcShiftAngle[LEFT][i];
            }
            wbc_reset_started_ = true;
        }

        auto smoothEval = [](double q0, double q1, double tau, double T, double &pos, double &vel, double &acc) {
            const double u = std::clamp(tau / T, 0.0, 1.0);
            const double s = 3.0 * u * u - 2.0 * u * u * u;
            const double ds = (6.0 * u - 6.0 * u * u) / T;
            const double dds = (6.0 - 12.0 * u) / (T * T);
            const double dq = q1 - q0;
            pos = q0 + dq * s;
            vel = dq * ds;
            acc = dq * dds;
        };

        const bool inSettle = (wbc_reset_time_ < tSettle);
        const double stageT = inSettle ? tSettle : tShift;
        const double stageTau = inSettle ? wbc_reset_time_ : (wbc_reset_time_ - tSettle);

        for (int i = 0; i < 6; ++i)
        {
            double rp, rv, ra, lp, lv, la;
            const double r0 = inSettle ? initJointStartTarget(i, RIGHT) : initJointMiddleTarget(i, RIGHT);
            const double r1 = inSettle ? initJointMiddleTarget(i, RIGHT) : initJointEndTarget(i, RIGHT);
            const double l0 = inSettle ? initJointStartTarget(i, LEFT) : initJointMiddleTarget(i, LEFT);
            const double l1 = inSettle ? initJointMiddleTarget(i, LEFT) : initJointEndTarget(i, LEFT);
            smoothEval(r0, r1, stageTau, stageT, rp, rv, ra);
            smoothEval(l0, l1, stageTau, stageT, lp, lv, la);
            robot_state.Target.RLeg.Joint_pos(i) = rp;
            robot_state.Target.RLeg.Joint_vel(i) = rv;
            robot_state.Target.RLeg.Joint_acc(i) = ra;
            robot_state.Target.LLeg.Joint_pos(i) = lp;
            robot_state.Target.LLeg.Joint_vel(i) = lv;
            robot_state.Target.LLeg.Joint_acc(i) = la;
        }

        wbc_reset_time_ += control_period_;
        if (wbc_reset_time_ > tTotal)
        {
            wbc_reset_time_ = tTotal;
            user_interface.traj_finish_flag = 1;
        }
    }

    void Trajectory::zjtwbcpose(UI::interface &user_interface, controller::PIState &robot_state)
    {

        //             x       y         z
        Eigen::Vector3d swingstate;
        Eigen::Vector3d touchstate;
        touchstate = {-0.022, -0.002, -0.185};
        robot_state.Target.RLeg.CoM_pos << -touchstate;
        swingstate = {-0.02, 0.14, -0.14};

        Eigen::Vector2d hipwidth;
        hipwidth = {0.0, 0.03};

        // 正向：Actual 关节 -> 实际脚位置 / 雅可比
        for (int i = 0; i < 6; ++i)
        {
            forward_kine_cal.jointAngel_input(i) =
                robot_state.Actual.RLeg.Joint_pos(i);
            forward_kine_cal.jointAngel_input(6 + i) =
                robot_state.Actual.LLeg.Joint_pos(i);
            forward_kine_cal.jointAngelV_input(i) =
                robot_state.Actual.RLeg.Joint_vel(i);
            forward_kine_cal.jointAngelV_input(6 + i) =
                robot_state.Actual.LLeg.Joint_vel(i);
        }
        forward_kine_cal.torso_input << robot_state.Actual.Torso.Torso_pos(3),
            robot_state.Actual.Torso.Torso_pos(4),
            robot_state.Actual.Torso.Torso_pos(5);
        forward_kine_cal.calculate_forward_kinematics(true);

        robot_state.Actual.RLeg.Foot_end_pos =
            forward_kine_cal.footState_output.block<3, 1>(0, 0);
        robot_state.Actual.LLeg.Foot_end_pos =
            forward_kine_cal.footState_output.block<3, 1>(3, 0);
        robot_state.Actual.RLeg.Foot_frame_pos =
            forward_kine_cal.footFramePos_output.block<3, 1>(0, 0);
        robot_state.Actual.LLeg.Foot_frame_pos =
            forward_kine_cal.footFramePos_output.block<3, 1>(3, 0);
        robot_state.Actual.RLeg.Foot_end_vel =
            forward_kine_cal.footStateV_output.block<3, 1>(0, 0);
        robot_state.Actual.LLeg.Foot_end_vel =
            forward_kine_cal.footStateV_output.block<3, 1>(3, 0);
        robot_state.Actual.RLeg.linkJacobian =
            forward_kine_cal.linkJacobian_right_output;
        robot_state.Actual.LLeg.linkJacobian =
            forward_kine_cal.linkJacobian_left_output;

        robot_state.Actual.RLeg.CoM_pos =
            forward_kine_cal.RcomState_output;
        robot_state.Actual.RLeg.CoM_vel =
            forward_kine_cal.RcomStateV_output;
        robot_state.Actual.LLeg.CoM_pos =
            forward_kine_cal.LcomState_output;
        robot_state.Actual.LLeg.CoM_vel =
            forward_kine_cal.LcomStateV_output;
        robot_state.Actual.CoM_pos =
            forward_kine_cal.CoM_pos_output;
        robot_state.Actual.CoM_vel =
            forward_kine_cal.CoM_vel_output;

        StateEstimation::velocityEstimator(robot_state, control_period_);

        // Torso position relative to the right support foot, expressed in the
        // world-aligned frame. Keep the orientation part of Torso_pos unchanged.
        // robot_state.Actual.Torso.Torso_pos.block<3, 1>(0, 0) =
        //     -robot_state.Actual.RLeg.Foot_end_pos;

        // Foot velocity from forward kinematics is world-aligned. Pinocchio's
        // floating-base linear velocity is expressed in the body frame, so
        // convert the torso world velocity back to the torso frame.
        // forward_kine_cal runs in yaw=0 frame, so rotate Foot_end_vel with yaw=0 as well
        const Eigen::Matrix3d torso_rotation = utilityHLQ::RPY2ROT(
            robot_state.Actual.Torso.Torso_pos(3),
            robot_state.Actual.Torso.Torso_pos(4),
            0.0);
        robot_state.Actual.Torso.Torso_vel.block<3, 1>(0, 0) =
            torso_rotation.transpose() *
            (-robot_state.Actual.RLeg.Foot_end_vel);

        robot_state.Target.RLeg.Foot_end_pos = robot_state.Actual.CoM_pos + touchstate;
        robot_state.Target.RLeg.Foot_end_vel.setZero();

        robot_state.Target.LLeg.Foot_end_pos = robot_state.Actual.CoM_pos + swingstate;
        robot_state.Target.LLeg.Foot_end_vel.setZero();

        for (int i = 0; i < 6; ++i)
        {
            inverse_kine_cal.jointAngel_input(i) =
                robot_state.Target.RLeg.Joint_pos(i);
            inverse_kine_cal.jointAngel_input(6 + i) =
                robot_state.Target.LLeg.Joint_pos(i);
            inverse_kine_cal.jointAngelV_input(i) =
                robot_state.Target.RLeg.Joint_vel(i);
            inverse_kine_cal.jointAngelV_input(6 + i) =
                robot_state.Target.LLeg.Joint_vel(i);
        }

        inverse_kine_cal.footState_input << robot_state.Target.RLeg.Foot_end_pos,
            robot_state.Target.LLeg.Foot_end_pos;

        inverse_kine_cal.footStateV_input
            << robot_state.Target.RLeg.Foot_end_vel,
            robot_state.Target.LLeg.Foot_end_vel;
        inverse_kine_cal.torso_input << robot_state.Actual.Torso.Torso_pos(3),
            robot_state.Actual.Torso.Torso_pos(4),
            robot_state.Actual.Torso.Torso_pos(5);
        inverse_kine_cal.calculate_inverse_kinematics(true);

        robot_state.Target.RLeg.Joint_pos =
            inverse_kine_cal.jointAngel_output.block<6, 1>(0, 0);
        robot_state.Target.LLeg.Joint_pos =
            inverse_kine_cal.jointAngel_output.block<6, 1>(6, 0);
        robot_state.Target.RLeg.Joint_vel =
            inverse_kine_cal.jointAngelV_output.block<6, 1>(0, 0);
        robot_state.Target.LLeg.Joint_vel =
            inverse_kine_cal.jointAngelV_output.block<6, 1>(6, 0);
    }

    void Trajectory::zjtikpose(UI::interface &user_interface, controller::PIState &robot_state)
    {
        // 正向：Actual 关节 -> 实际脚位置 / 雅可比
        for (int i = 0; i < 6; ++i)
        {
            forward_kine_cal.jointAngel_input(i) =
                robot_state.Actual.RLeg.Joint_pos(i);
            forward_kine_cal.jointAngel_input(6 + i) =
                robot_state.Actual.LLeg.Joint_pos(i);
            forward_kine_cal.jointAngelV_input(i) =
                robot_state.Actual.RLeg.Joint_vel(i);
            forward_kine_cal.jointAngelV_input(6 + i) =
                robot_state.Actual.LLeg.Joint_vel(i);
        }
        forward_kine_cal.torso_input << robot_state.Actual.Torso.Torso_pos(3),
            robot_state.Actual.Torso.Torso_pos(4),
            robot_state.Actual.Torso.Torso_pos(5);
        forward_kine_cal.calculate_forward_kinematics();

        robot_state.Actual.RLeg.Foot_end_pos =
            forward_kine_cal.footState_output.block<3, 1>(0, 0);
        robot_state.Actual.LLeg.Foot_end_pos =
            forward_kine_cal.footState_output.block<3, 1>(3, 0);
        robot_state.Actual.RLeg.Foot_frame_pos =
            forward_kine_cal.footFramePos_output.block<3, 1>(0, 0);
        robot_state.Actual.LLeg.Foot_frame_pos =
            forward_kine_cal.footFramePos_output.block<3, 1>(3, 0);
        robot_state.Actual.RLeg.Foot_end_vel =
            forward_kine_cal.footStateV_output.block<3, 1>(0, 0);
        robot_state.Actual.LLeg.Foot_end_vel =
            forward_kine_cal.footStateV_output.block<3, 1>(3, 0);
        robot_state.Actual.RLeg.linkJacobian =
            forward_kine_cal.linkJacobian_right_output;
        robot_state.Actual.LLeg.linkJacobian =
            forward_kine_cal.linkJacobian_left_output;

        // 逆向：目标脚位置 -> 髋 3 + 膝，踝补平
        for (int i = 0; i < 6; ++i)
        {
            inverse_kine_cal.jointAngel_input(i) =
                robot_state.Target.RLeg.Joint_pos(i);
            inverse_kine_cal.jointAngel_input(6 + i) =
                robot_state.Target.LLeg.Joint_pos(i);
            inverse_kine_cal.jointAngelV_input(i) =
                robot_state.Target.RLeg.Joint_vel(i);
            inverse_kine_cal.jointAngelV_input(6 + i) =
                robot_state.Target.LLeg.Joint_vel(i);
        }
        robot_state.Target.RLeg.Foot_end_pos << user_interface.ndesired_rfoot_x, user_interface.ndesired_rfoot_y - 0.1, user_interface.ndesired_rfoot_z - robot_state.Target.Torso.Torso_pos(2);
        robot_state.Target.LLeg.Foot_end_pos << user_interface.ndesired_lfoot_x, user_interface.ndesired_lfoot_y + 0.1, user_interface.ndesired_lfoot_z - robot_state.Target.Torso.Torso_pos(2);
        inverse_kine_cal.footState_input << robot_state.Target.RLeg.Foot_end_pos,
            robot_state.Target.LLeg.Foot_end_pos;
        // inverse_kine_cal.footState_input << 0.0, 0.0, -robot_state.Target.Torso.Torso_pos(2), 0.0, 0.0, -robot_state.Target.Torso.Torso_pos(2);

        inverse_kine_cal.footStateV_input
            << robot_state.Target.RLeg.Foot_end_vel,
            robot_state.Target.LLeg.Foot_end_vel;
        inverse_kine_cal.torso_input << robot_state.Actual.Torso.Torso_pos(3),
            robot_state.Actual.Torso.Torso_pos(4),
            robot_state.Actual.Torso.Torso_pos(5);
        inverse_kine_cal.calculate_inverse_kinematics();

        robot_state.Target.RLeg.Joint_pos =
            inverse_kine_cal.jointAngel_output.block<6, 1>(0, 0);
        robot_state.Target.LLeg.Joint_pos =
            inverse_kine_cal.jointAngel_output.block<6, 1>(6, 0);
        robot_state.Target.RLeg.Joint_vel =
            inverse_kine_cal.jointAngelV_output.block<6, 1>(0, 0);
        robot_state.Target.LLeg.Joint_vel =
            inverse_kine_cal.jointAngelV_output.block<6, 1>(6, 0);
    }

} // namespace zjt_pi
