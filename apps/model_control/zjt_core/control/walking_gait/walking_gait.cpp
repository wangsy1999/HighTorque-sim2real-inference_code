// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "control/walking_gait/walking_gait.hpp"

namespace zjt_pi
{

    WalkingGait::WalkingGait(const std::string &urdf_path)
        : trajectory_(urdf_path),
          torque_(urdf_path)
    {
    }

    void WalkingGait::setControlPeriodTime(double period_sec)
    {
        trajectory_.setControlPeriodTime(period_sec);
    }

    void WalkingGait::ZJTgetWalkingGaitAndControlValue(
        UI::interface &user_interface, controller::PIState &robot_state)
    {
        const int command = user_interface.nRobotState;

        if (command != last_command_)
        {
            if (command == rs_wait)
                trajectory_.beginWait();
            if (command == rs_reset)
                trajectory_.beginReset();
            if (command == rs_walk)
                trajectory_.beginWalk();
            if (command == rs_stand)
            {
                trajectory_.beginWbcReset();
                user_interface.traj_finish_flag = 0;
            }
            last_command_ = command;
        }

        switch (command)
        {
        case rs_reset:
            trajectory_.initRobotHomePosition(robot_state);
            break;

        case rs_test:
            trajectory_.zjtSinTestPosition(robot_state);
            break;

        case rs_walk:
            trajectory_.zjtwalkpose(user_interface, robot_state);
            break;

        case rs_iktest:
            trajectory_.zjtikpose(user_interface, robot_state);
            break;
        case rs_stand:
            if (user_interface.traj_finish_flag == 0)
            {
                trajectory_.initRobotwbcPosition(user_interface, robot_state);
            }
            else
            {
                trajectory_.zjtwbcpose(user_interface, robot_state);
            }
            break;

        case rs_wait:
        default:
            trajectory_.waitRobotFixedPosition(robot_state);
            break;
        }

        torque_.calculateTorque(user_interface, robot_state);
    }

} // namespace zjt_pi
