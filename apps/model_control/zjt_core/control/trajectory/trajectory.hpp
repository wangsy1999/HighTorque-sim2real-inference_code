// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// control/trajectory/trajectory.hpp
//
// 轨迹层：只负责生成 Target。
// 当前提供：
//   waitRobotFixedPosition : Target = Actual
//   initRobotHomePosition  : 从当前 Actual 插值到固定复位位姿
//   zjtcentralpose         : 暂定保持 Actual

#ifndef ZJT_PI_CONTROL_TRAJECTORY_HPP
#define ZJT_PI_CONTROL_TRAJECTORY_HPP

#include "api/robot_model.hpp"
#include "api/ui_interface.hpp"
#include "api/user_data.hpp"
#include "control/pi_opt/kinematics/fn_kinematics_trans.hpp"

#include <string>

namespace zjt_pi
{

    class Trajectory
    {
    public:
        explicit Trajectory(const std::string &urdf_path = "");

        void setControlPeriodTime(double period_sec);
        void beginWait();
        void beginReset();
        void beginWalk();
        void beginWbcReset();

        void waitRobotFixedPosition(controller::PIState &robot_state);
        void initRobotHomePosition(controller::PIState &robot_state);
        void zjtwalkpose(UI::interface &user_interface, controller::PIState &robot_state);
        void zjtSinTestPosition(controller::PIState &robot_state);
        void zjtikpose(UI::interface &user_interface, controller::PIState &robot_state);
        void zjtwbcpose(UI::interface &user_interface, controller::PIState &robot_state);
        void initRobotwbcPosition(UI::interface &user_interface, controller::PIState &robot_state);

    private:
        fn_kinematics_trans forward_kine_cal;
        fn_kinematics_trans inverse_kine_cal;

        double control_period_ = 0.004;

        const double gdInitPosTime = 1.0; // [s]
        bool wait_latched_ = false;
        bool reset_started_ = false;
        double reset_time_ = 0.0;
        double wbc_reset_time_ = 0.0;
        bool wbc_reset_started_ = false;
        double walk_time_total_ = 0.0;
        double walk_time_swing_ = 0.0;
        bool walk_yaw_initialized_ = false;
        double walk_yaw_ref_ = 0.0;
        Eigen::Vector2d walk_foot_placement_ = Eigen::Vector2d::Zero();

        double sin_time = 0.0;

        int stepnumber = 0;
        int legstate_rightsupportflag = 0;
        int legstate_leftsupportflag = 0;

        Eigen::MatrixXd initWalkLengthStartTarget;
        Eigen::MatrixXd initWalkLengthMiddleTarget;
        Eigen::MatrixXd initWalkLengthEndTarget;
        Eigen::MatrixXd initWalkLengthInterpResult;

        Eigen::MatrixXd initFootXYStartTarget;
        Eigen::MatrixXd initFootXYMiddleTarget;
        Eigen::MatrixXd initFootXYEndTarget;
        Eigen::MatrixXd initFootXYInterpResult;

        Eigen::MatrixXd initJointStartTarget;
        Eigen::MatrixXd initJointMiddleTarget;
        Eigen::MatrixXd initJointEndTarget;
        Eigen::MatrixXd initJointInterpResult;
    };

} // namespace zjt_pi

#endif // ZJT_PI_CONTROL_TRAJECTORY_HPP
