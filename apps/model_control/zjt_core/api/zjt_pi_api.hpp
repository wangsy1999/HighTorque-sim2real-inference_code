// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

// api/zjt_pi_api.hpp
//
// 数据/控制接口层：
//   UserData -> robot_state.Actual
//   ZJTwalkingLoop
//   robot_state.Target -> UserData
//
// 不包含 ROS 订阅/发布，也不包含控制算法。

#ifndef ZJT_PI_CONTROL_ZJT_PI_API_HPP
#define ZJT_PI_CONTROL_ZJT_PI_API_HPP

#include "api/robot_model.hpp"
#include "control/utilityHLQ/utilityHLQ.hpp"
#include "api/ui_interface.hpp"
#include "api/user_data.hpp"

#include <string>

namespace zjt_pi
{

    class ZjtPiApi
    {
    public:
        ~ZjtPiApi();

        void setRecordCsv(bool enabled, const std::string &log_dir = "data_log")
        {
            record_csv_ = enabled;
            csv_log_dir_ = log_dir;
        }

        // 一帧 API 执行顺序
        void StateZjtPiRunning(UserData &user_cmd,
                               controller::PIState &robot_state,
                               UI::interface &ui_state);

        void fnGet_ZjtPi_DeviceData(UserData &user_cmd,
                                    controller::PIState &robot_state);
        void fnGet_ZjtPi_UserCommand(UserData &user_cmd,
                                     UI::interface &ui_state);
        void fnSet_ZjtPi_ControlData(controller::PIState &robot_state,
                                     UserData &user_cmd);

        void fnSet_ZjtPi_DataRecoder(controller::PIState &robot_state,
                                     UserData &user_cmd);

    private:
        static constexpr double kJointVelocityFilterAlpha = 0.2;
        static constexpr double kTorsoGyroFilterAlpha = 0.1;
        static constexpr double kTorsoAccFilterAlpha = 0.1;
        static constexpr double kJointTorqueFilterAlpha = 0.1;

        utilityHLQ::Filter<double> joint_vel_left_filter_[kJointNum];
        utilityHLQ::Filter<double> joint_vel_right_filter_[kJointNum];
        utilityHLQ::Filter<double> joint_torque_left_filter_[kJointNum];
        utilityHLQ::Filter<double> joint_torque_right_filter_[kJointNum];
        utilityHLQ::Filter<double> torso_gyro_filter_[3];
        utilityHLQ::Filter<double> torso_acc_filter_[3];
        bool record_csv_ = false;
        std::string csv_log_dir_ = "data_log";
    };

} // namespace zjt_pi

#endif // ZJT_PI_CONTROL_ZJT_PI_API_HPP
