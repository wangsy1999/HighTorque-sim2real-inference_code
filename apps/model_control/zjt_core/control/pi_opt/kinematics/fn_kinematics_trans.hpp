// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#ifndef SLIPTRANS_HPP
#define SLIPTRANS_HPP

#include <iostream>
#include <string>

#include <Eigen/Core>
#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <pinocchio/fwd.hpp>
#include <pinocchio/spatial/explog.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/algorithm/model.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/center-of-mass.hpp>
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/spatial/se3.hpp>
#include <pinocchio/multibody/fwd.hpp>
#include <pinocchio/multibody/joint/joint-generic.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/algorithm/rnea.hxx>
#include "control/pi_opt/zjt_urdf_loader.hpp"

#include "api/robot_model.hpp"
#include "api/user_data.hpp"
#include "hlqGeneralQPForm.hpp"
#include "IKQP/IkQPform.hpp"

class fn_kinematics_trans
{
public:
    explicit fn_kinematics_trans(const std::string &urdf_path = "");
    ~fn_kinematics_trans();

    void setTimeStep(double dt);

    // hiproll hipyaw hippitch kneepitch anklepitch ankleroll
    Eigen::Matrix<double, 12, 1> jointAngel_output;  // 6right 6left
    Eigen::Matrix<double, 12, 1> jointAngelV_output; // 6right 6left

    Eigen::Matrix<double, 6, 1> footState_output;  // 3right 3left (Rfootp/Lfootp)
    Eigen::Matrix<double, 6, 1> footFramePos_output = Eigen::Matrix<double, 6, 1>::Zero(); // 3right 3left (Rfootr/Lfootr)
    Eigen::Matrix<double, 6, 1> footStateV_output; // 3right 3left

    Eigen::Matrix<double, 12, 1> jointAngel_input;  // 6right 6left
    Eigen::Matrix<double, 12, 1> jointAngelV_input; // 6right 6left

    Eigen::Matrix<double, 6, 1> footState_input;  // 3right 3left
    Eigen::Matrix<double, 6, 1> footStateV_input; // 3right 3left

    Eigen::Matrix<double, 3, 6> linkJacobian_right_output;
    Eigen::Matrix<double, 3, 6> linkJacobian_left_output;

    Eigen::Matrix<double, 6, 6> FullJacobian_right_output;
    Eigen::Matrix<double, 6, 6> FullJacobian_left_output;

    // 整体 CoM，世界系（基座原点为 0）
    Eigen::Matrix<double, 3, 1> CoM_pos_output;
    Eigen::Matrix<double, 3, 1> CoM_vel_output;
    // 右/左脚到 CoM 的位置、速度，世界系
    Eigen::Matrix<double, 3, 1> RcomState_output;
    Eigen::Matrix<double, 3, 1> RcomStateV_output;
    Eigen::Matrix<double, 3, 1> LcomState_output;
    Eigen::Matrix<double, 3, 1> LcomStateV_output;

    // roll pitch yaw
    Eigen::Matrix<double, 3, 1> torso_input;

    // 默认不引入上身姿态，保持原行走/IK 路径的行为。
    void calculate_forward_kinematics(bool consider_torso = false);
    void calculate_inverse_kinematics(bool consider_torso = false);

private:
    double Time_step = 0.005; // control period

    ikQP ikcalculate;

    zjt_pi::controller::RobotState InverseKinematic;

    void Forward_Kine(zjt_pi::UserData &robot_cal, Eigen::Matrix<double, 3, 1> &torso_rot);
    void Inverse_Kine(zjt_pi::UserData &robot_cal, Eigen::Matrix<double, 3, 1> &torso_rot);

    Eigen::VectorXd joint_angle, joint_vel, joint_angleIK, joint_velIK;

    Eigen::Vector3d Lfoot_pos;
    Eigen::Vector3d Rfoot_pos;
    Eigen::Vector3d torso_pos;
    Eigen::Vector3d com_pos;

    Eigen::Vector3d Lfoot_vel;
    Eigen::Vector3d Rfoot_vel;
    Eigen::Vector3d torso_vel;
    Eigen::Vector3d com_vel;

    int Rfoot_id;
    int Lfoot_id;
    int torso_id;
    int rfoot_joint_id;
    int lfoot_joint_id;

    int Rfoot_frame_id;
    int Lfoot_frame_id;

    int Rfoot_id_IK;
    int Lfoot_id_IK;
    int torso_id_IK;
    int rfoot_joint_id_IK;
    int lfoot_joint_id_IK;
    int rfoot_frame_id_IK;
    int lfoot_frame_id_IK;

    pinocchio::Model model_;
    pinocchio::Model model_IK;

    pinocchio::Data data_;
    pinocchio::Data data_IK;

    Eigen::VectorXd q_;
    Eigen::VectorXd q_IK;
    Eigen::VectorXd q_ikref;

    Eigen::VectorXd qd_;
    Eigen::VectorXd qd_IK;

    pinocchio::Data::Matrix6x J_r;
    pinocchio::Data::Matrix6x J_l;

    pinocchio::Data::Matrix6x J_r_frame;
    pinocchio::Data::Matrix6x J_l_frame;

#ifdef ZJT_PI_DEFAULT_URDF
    std::string urdf_file = ZJT_PI_DEFAULT_URDF;
    std::string urdf_file_IK = ZJT_PI_DEFAULT_URDF;
#else
    std::string urdf_file = "apps/model_control/zjt_core/control/pi_opt/Pi_S_12L0A0G0H0W_261103.urdf";
    std::string urdf_file_IK = "apps/model_control/zjt_core/control/pi_opt/Pi_S_12L0A0G0H0W_261103.urdf";
#endif
};

#endif // SLIPTRANS_HPP
