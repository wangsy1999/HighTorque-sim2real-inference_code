// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#ifndef ZJT_PI_CONTROL_ZJT_PI_RUNTIME_HPP
#define ZJT_PI_CONTROL_ZJT_PI_RUNTIME_HPP

#include "api/robot_model.hpp"
#include "api/ui_interface.hpp"
#include "api/user_data.hpp"
#include "api/zjt_pi_api.hpp"

#include <array>
#include <string>

namespace zjt_pi
{

    /**
     * @brief Native (non-ROS) adapter around ZjtPiApi.
     *
     * Joint input/output arrays use the controller's internal order:
     *   [RIGHT 0..5, LEFT 0..5]
     * with each leg ordered as:
     *   hip_pitch, hip_roll, thigh/yaw, calf/knee, ankle_pitch, ankle_roll
     */
    class ZjtPiRuntime
    {
    public:
        explicit ZjtPiRuntime(double controlPeriodSec = 0.005,
                              const std::string &urdfPath = "");

        void setRecordCsv(bool enabled, const std::string &logDir = "data_log")
        {
            api_.setRecordCsv(enabled, logDir);
        }

        // Sensor data in controller joint order. IMU values in SI units (rad, rad/s, m/s^2).
        void setSensor(const std::array<double, kJointNum * kLegNum> &q,
                       const std::array<double, kJointNum * kLegNum> &dq,
                       const std::array<double, kJointNum * kLegNum> &tau,
                       double roll, double pitch, double yaw,
                       double wx, double wy, double wz,
                       double ax, double ay, double az);

        void setDesired(const UserInterface &desired);
        const UserInterface &desired() const { return desired_; }

        // Runs one complete API frame: UserData -> ZjtPiApi -> target arrays.
        void step();

        int mode() const { return desired_.command; }

        const std::array<double, kJointNum * kLegNum> &targetPos() const { return targetPos_; }
        const std::array<double, kJointNum * kLegNum> &targetVel() const { return targetVel_; }
        const std::array<double, kJointNum * kLegNum> &targetTau() const { return targetTau_; }

        struct MitCommand
        {
            std::array<double, kJointNum * kLegNum> kp{}, kd{}, feedforward{};
        };
        const MitCommand &mit() const { return mit_; }

        const UserData &userData() const { return userData_; }
        const controller::PIState &robotState() const { return robotState_; }

    private:
        MitCommand mit_;
        ZjtPiApi api_;
        UserData userData_{};
        controller::PIState robotState_{};
        UI::interface uiState_{};
        UserInterface desired_{};
        std::array<double, kJointNum * kLegNum> targetPos_{};
        std::array<double, kJointNum * kLegNum> targetVel_{};
        std::array<double, kJointNum * kLegNum> targetTau_{};
    };

} // namespace zjt_pi

#endif // ZJT_PI_CONTROL_ZJT_PI_RUNTIME_HPP
