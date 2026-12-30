// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#ifndef ZJT_PI_WBC_API_HPP
#define ZJT_PI_WBC_API_HPP

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <pinocchio/algorithm/center-of-mass-derivatives.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include "control/pi_opt/zjt_urdf_loader.hpp"

#include "control/pi_opt/dynamics/WBCQP/zjtwbcQPbased.hpp"
#include "control/torque/BasedPDController.hpp"

#include <string>

// WBC calculation/solver data. Kept here together with the WBC API instead
// of introducing a separate parameter header.
struct wbc_para
{
    Eigen::Matrix<double, 3, 1> ref_centroid_Acc = Eigen::Matrix<double, 3, 1>::Zero();
    Eigen::Matrix<double, 3, 1> ref_foot_Acc = Eigen::Matrix<double, 3, 1>::Zero();
    Eigen::Matrix<double, 12, 1> ref_joint_Acc = Eigen::Matrix<double, 12, 1>::Zero();
    Eigen::Matrix<double, 3, 1> ref_torso_Acc = Eigen::Matrix<double, 3, 1>::Zero();
    Eigen::Matrix<double, 3, 1> ref_force = Eigen::Matrix<double, 3, 1>::Zero();

    Eigen::Matrix<double, 18, 18> M = Eigen::Matrix<double, 18, 18>::Zero();
    Eigen::Matrix<double, 18, 1> N = Eigen::Matrix<double, 18, 1>::Zero();

    // Right support foot 6D contact wrench and its acceleration constraint.
    Eigen::Matrix<double, 6, 18> J_contact = Eigen::Matrix<double, 6, 18>::Zero();
    Eigen::Matrix<double, 6, 1> J_contact_dotqdot = Eigen::Matrix<double, 6, 1>::Zero();

    // CoM relative to the right support foot (Rfootp).
    Eigen::Matrix<double, 3, 18> Jct = Eigen::Matrix<double, 3, 18>::Zero();
    Eigen::Matrix<double, 3, 1> Jctdotqdot = Eigen::Matrix<double, 3, 1>::Zero();

    // Left swing foot relative to the CoM.
    Eigen::Matrix<double, 3, 18> Jee = Eigen::Matrix<double, 3, 18>::Zero();
    Eigen::Matrix<double, 3, 1> Jeedotqdot = Eigen::Matrix<double, 3, 1>::Zero();
};

// Whole-body control dynamics calculator.
// Only the right foot is in contact; the contact variable is one 6D wrench.
class fn_wbc_trans
{
public:
    explicit fn_wbc_trans(const std::string &urdf_path = "");
    ~fn_wbc_trans();

    // 6D torso pose/twist:
    //   torsoAngle  = [x, y, z, roll, pitch, yaw]
    //   torsoAngleV = [vx, vy, vz, wx, wy, wz]
    Eigen::Matrix<double, 6, 1> act_torsoAngle_input = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> act_torsoAngleV_input = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> ref_torsoAngle_input = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> ref_torsoAngleV_input = Eigen::Matrix<double, 6, 1>::Zero();

    // Joint order: right 6, left 6.
    Eigen::Matrix<double, 12, 1> act_jointAngel_input = Eigen::Matrix<double, 12, 1>::Zero();
    Eigen::Matrix<double, 12, 1> act_jointAngelV_input = Eigen::Matrix<double, 12, 1>::Zero();
    Eigen::Matrix<double, 12, 1> ref_jointAngel_input = Eigen::Matrix<double, 12, 1>::Zero();
    Eigen::Matrix<double, 12, 1> ref_jointAngelV_input = Eigen::Matrix<double, 12, 1>::Zero();

    // CoM relative to the right support foot (Rfootp).
    Eigen::Matrix<double, 3, 1> act_centriodPos_input = Eigen::Matrix<double, 3, 1>::Zero();
    Eigen::Matrix<double, 3, 1> act_centriodVel_input = Eigen::Matrix<double, 3, 1>::Zero();
    Eigen::Matrix<double, 3, 1> ref_centriodPos_input = Eigen::Matrix<double, 3, 1>::Zero();
    Eigen::Matrix<double, 3, 1> ref_centriodVel_input = Eigen::Matrix<double, 3, 1>::Zero();

    // Foot end positions/velocities relative to CoM: 3 right, 3 left.
    Eigen::Matrix<double, 6, 1> act_footPos_input = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> act_footVel_input = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> ref_footPos_input = Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> ref_footVel_input = Eigen::Matrix<double, 6, 1>::Zero();

    // Right support foot force reference in the world frame.
    // Only the first 3 entries are used; WBC rotates them into Rfootr.
    Eigen::Matrix<double, 6, 1> ref_Forece_input = Eigen::Matrix<double, 6, 1>::Zero();

    // Optimized outputs.
    Eigen::Matrix<double, 12, 1> jointAngelA_output = Eigen::Matrix<double, 12, 1>::Zero();
    Eigen::Matrix<double, 12, 1> tau_output = Eigen::Matrix<double, 12, 1>::Zero();
    Eigen::Matrix<double, 6, 1> Forece_output = Eigen::Matrix<double, 6, 1>::Zero();

    // Kept for compatibility with the old call style.
    void calculate_wbc_torque();

private:
    Controller::PDController wbc_jointfeedforwardLegPD[6];
    Controller::PDController wbc_torsoPD[3];
    Controller::PDController wbc_foot_endPD[3];
    Controller::PDController wbc_centroidPD[3];

    wbcQP calculatewbc;
    wbc_para solver_state;

    pinocchio::Model model_;
    pinocchio::Data data_;

    Eigen::VectorXd q_;
    Eigen::VectorXd qd_;
    Eigen::VectorXd qdd_;

    int Rfoot_contact_id_ = -1; // Rfootr: 6D foot frame / contact wrench
    int Lfoot_contact_id_ = -1; // Lfootr
    int rfoot_joint_id_ = -1;   // rfootpitch: foot point used by trajectory/IK
    int lfoot_joint_id_ = -1;   // lfootpitch

    Eigen::Matrix<double, 6, Eigen::Dynamic> J_contact_;
    Eigen::Matrix<double, 6, Eigen::Dynamic> Jdot_contact_;
    Eigen::Matrix<double, 6, Eigen::Dynamic> J_Rfoot_joint_;
    Eigen::Matrix<double, 6, Eigen::Dynamic> J_Lfoot_joint_;
    Eigen::Matrix<double, 6, Eigen::Dynamic> Jdot_Rfoot_joint_;
    Eigen::Matrix<double, 6, Eigen::Dynamic> Jdot_Lfoot_joint_;

    Eigen::Matrix<double, 3, Eigen::Dynamic> J_com_;
    Eigen::Matrix<double, 3, Eigen::Dynamic> Jdot_com_dq_;

#ifdef ZJT_PI_DEFAULT_URDF
    std::string urdf_file_WBC = ZJT_PI_DEFAULT_URDF;
#else
    std::string urdf_file_WBC =
        "apps/model_control/zjt_core/control/pi_opt/Pi_S_12L0A0G0H0W_261103.urdf";
#endif
};

#endif // ZJT_PI_WBC_API_HPP
