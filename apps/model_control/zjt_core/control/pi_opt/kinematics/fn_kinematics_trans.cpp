// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "fn_kinematics_trans.hpp"

#include <algorithm>
#include <cmath>

#include "hlqGeneralQPForm.hpp"
#include "control/utilityHLQ/utilityHLQ.hpp"

using namespace pinocchio;

fn_kinematics_trans::fn_kinematics_trans(const std::string &urdf_path)
{
    if (!urdf_path.empty())
    {
        urdf_file = urdf_path;
        urdf_file_IK = urdf_path;
    }
    joint_angle.resize(12, 1);
    joint_angleIK.resize(12, 1);
    joint_vel.resize(12, 1);
    joint_velIK.resize(12, 1);

    zjt_urdf::buildModel(urdf_file, model_);
    zjt_urdf::buildModel(urdf_file_IK, model_IK);

    J_r.resize(6, model_.nv);
    J_l.resize(6, model_.nv);
    J_r_frame.resize(6, model_.nv);
    J_l_frame.resize(6, model_.nv);

    data_ = pinocchio::Data(model_);
    data_IK = pinocchio::Data(model_IK);

    q_ = pinocchio::neutral(model_);
    q_IK = pinocchio::neutral(model_IK);
    q_ikref = pinocchio::neutral(model_IK);
    qd_ = Eigen::VectorXd::Zero(model_.nv);
    qd_IK = Eigen::VectorXd::Zero(model_IK.nv);

    q_ikref.setZero();
    joint_angle.setZero();
    joint_vel.setZero();

    Lfoot_id = model_.getFrameId("Lfootp");
    Rfoot_id = model_.getFrameId("Rfootp");
    torso_id = model_.getFrameId("torso");

    // 脚部 mesh/footr frame，用于完整 6D 足端雅可比。
    Lfoot_frame_id = model_.getFrameId("Lfootr");
    Rfoot_frame_id = model_.getFrameId("Rfootr");

    Lfoot_id_IK = model_IK.getFrameId("Lfootp");
    Rfoot_id_IK = model_IK.getFrameId("Rfootp");
    torso_id_IK = model_IK.getFrameId("torso");

    rfoot_joint_id = model_.getJointId("rfootpitch");
    lfoot_joint_id = model_.getJointId("lfootpitch");

    rfoot_joint_id_IK = model_IK.getJointId("rfootpitch");
    lfoot_joint_id_IK = model_IK.getJointId("lfootpitch");

    rfoot_frame_id_IK = model_IK.getFrameId("Rfootr");
    lfoot_frame_id_IK = model_IK.getFrameId("Lfootr");

    J_r.setZero();
    J_l.setZero();
    J_r_frame.setZero();
    J_l_frame.setZero();

    std::cout
        << "model name: " << model_.name << std::endl;
    std::cout << "joint number: " << model_.nq << std::endl;
    std::cout << "frame number: " << model_.nframes << std::endl;
}

fn_kinematics_trans::~fn_kinematics_trans()
{
}

void fn_kinematics_trans::setTimeStep(double dt)
{
    if (dt > 0.0)
        Time_step = dt;
}

void fn_kinematics_trans::calculate_forward_kinematics(bool consider_torso)
{
    joint_angle = jointAngel_input;
    joint_vel = jointAngelV_input;

    q_.setZero();
    qd_.setZero();

    q_.block<7, 1>(0, 0) << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0;

    Eigen::Matrix<double, 4, 1> torso_quat;
    if (consider_torso)
    {
        torso_quat = utilityHLQ::RPY2QUAT(torso_input[0], torso_input[1], 0.0);
    }
    else
    {
        torso_quat = utilityHLQ::RPY2QUAT(torso_input[0] * 0, torso_input[1] * 0, 0.0);
    }
    q_.block<4, 1>(3, 0) << torso_quat;
    // Pinocchio 顺序：左腿 q[7..12]，右腿 q[13..18]
    q_.block<6, 1>(7, 0) = joint_angle.block<6, 1>(6, 0);
    q_.block<6, 1>(13, 0) = joint_angle.block<6, 1>(0, 0);
    qd_.block<6, 1>(6, 0) = joint_vel.block<6, 1>(6, 0);
    qd_.block<6, 1>(12, 0) = joint_vel.block<6, 1>(0, 0);

    pinocchio::forwardKinematics(model_, data_, q_, qd_);
    pinocchio::updateFramePlacements(model_, data_);
    pinocchio::computeJointJacobians(model_, data_, q_);

    torso_pos = data_.oMf[torso_id].translation();
    Rfoot_pos = data_.oMf[Rfoot_id].translation();
    Lfoot_pos = data_.oMf[Lfoot_id].translation();

    Rfoot_vel = pinocchio::getFrameVelocity(
                    model_, data_, Rfoot_id,
                    pinocchio::LOCAL_WORLD_ALIGNED)
                    .linear();
    Lfoot_vel = pinocchio::getFrameVelocity(
                    model_, data_, Lfoot_id,
                    pinocchio::LOCAL_WORLD_ALIGNED)
                    .linear();

    footState_output.block<3, 1>(0, 0) = Rfoot_pos;
    footState_output.block<3, 1>(3, 0) = Lfoot_pos;
    footFramePos_output.block<3, 1>(0, 0) = data_.oMf[Rfoot_frame_id].translation();
    footFramePos_output.block<3, 1>(3, 0) = data_.oMf[Lfoot_frame_id].translation();
    footStateV_output.block<3, 1>(0, 0) = Rfoot_vel;
    footStateV_output.block<3, 1>(3, 0) = Lfoot_vel;

    // com calculate
    pinocchio::centerOfMass(model_, data_, q_, qd_, true);

    com_vel = data_.vcom[0];
    com_pos = data_.com[0];

    // 整体质心（Pinocchio 输出，世界系，基座原点为 0）。
    CoM_pos_output = com_pos;
    CoM_vel_output = com_vel;

    // 相对支撑脚质心，世界系；供 WBC 单脚支撑/支撑脚坐标系使用。
    RcomState_output = com_pos - Rfoot_pos;
    RcomStateV_output = com_vel - Rfoot_vel;
    LcomState_output = com_pos - Lfoot_pos;
    LcomStateV_output = com_vel - Lfoot_vel;

    jointAngel_output = joint_angle;
    jointAngelV_output = joint_vel;

    // 原来的 joint Jacobian，保持不动，给 linkJacobian 使用。
    J_r.setZero();
    J_l.setZero();
    pinocchio::getJointJacobian(model_, data_, rfoot_joint_id,
                                pinocchio::LOCAL_WORLD_ALIGNED, J_r);
    pinocchio::getJointJacobian(model_, data_, lfoot_joint_id,
                                pinocchio::LOCAL_WORLD_ALIGNED, J_l);

    // 新增的完整 6D 足端 frame Jacobian。
    J_r_frame.setZero();
    J_l_frame.setZero();
    pinocchio::getFrameJacobian(model_, data_, Rfoot_frame_id,
                                pinocchio::LOCAL_WORLD_ALIGNED, J_r_frame);
    pinocchio::getFrameJacobian(model_, data_, Lfoot_frame_id,
                                pinocchio::LOCAL_WORLD_ALIGNED, J_l_frame);

    for (int i = 0; i < 6; ++i)
    {
        linkJacobian_right_output.block<3, 1>(0, i) =
            J_r.block<3, 1>(0, 12 + i);
        linkJacobian_left_output.block<3, 1>(0, i) =
            J_l.block<3, 1>(0, 6 + i);

        FullJacobian_right_output.block<6, 1>(0, i) =
            J_r_frame.block<6, 1>(0, 12 + i);
        FullJacobian_left_output.block<6, 1>(0, i) =
            J_l_frame.block<6, 1>(0, 6 + i);
    }
}

void fn_kinematics_trans::calculate_inverse_kinematics(bool consider_torso)
{
    joint_angle = jointAngel_input;
    joint_vel = jointAngelV_input;

    q_IK.setZero();
    qd_IK.setZero();
    constexpr int float_q = 7;
    constexpr int float_qd = 7;
    q_IK.block<4, 1>(3, 0) << 0, 0, 0, 1;
    // Pinocchio 顺序：左腿 q[7..12]，右腿 q[13..18]
    q_IK.block<6, 1>(7, 0) = joint_angle.block<6, 1>(6, 0);
    q_IK.block<6, 1>(13, 0) = joint_angle.block<6, 1>(0, 0);
    qd_IK.block<6, 1>(6, 0) = joint_vel.block<6, 1>(6, 0);
    qd_IK.block<6, 1>(12, 0) = joint_vel.block<6, 1>(0, 0);

    pinocchio::framesForwardKinematics(model_IK, data_IK, q_IK);
    pinocchio::computeJointJacobians(model_IK, data_IK, q_IK);

    Rfoot_pos = data_IK.oMf[Rfoot_id_IK].translation();
    Lfoot_pos = data_IK.oMf[Lfoot_id_IK].translation();

    InverseKinematic.RLeg.Joint_pos = joint_angle.block<6, 1>(0, 0);
    InverseKinematic.RLeg.Joint_vel = joint_vel.block<6, 1>(0, 0);
    InverseKinematic.LLeg.Joint_pos = joint_angle.block<6, 1>(6, 0);
    InverseKinematic.LLeg.Joint_vel = joint_vel.block<6, 1>(6, 0);
    InverseKinematic.RLeg.Foot_end_pos = Rfoot_pos;
    InverseKinematic.LLeg.Foot_end_pos = Lfoot_pos;

    pinocchio::Data::Matrix6x Jr_IK;
    Jr_IK.resize(6, model_IK.nv);
    Jr_IK.setZero();
    pinocchio::Data::Matrix6x Jl_IK;
    Jl_IK.resize(6, model_IK.nv);
    Jl_IK.setZero();

    pinocchio::getJointJacobian(model_IK, data_IK, rfoot_joint_id_IK,
                                pinocchio::LOCAL_WORLD_ALIGNED, Jr_IK);
    pinocchio::getJointJacobian(model_IK, data_IK, lfoot_joint_id_IK,
                                pinocchio::LOCAL_WORLD_ALIGNED, Jl_IK);

    InverseKinematic.RLeg.linkJacobian = Jr_IK.block<3, 6>(0, 12);
    InverseKinematic.LLeg.linkJacobian = Jl_IK.block<3, 6>(0, 6);

    Eigen::VectorXd targetPosition = Eigen::VectorXd::Zero(6);
    Eigen::VectorXd targetVelocity = Eigen::VectorXd::Zero(6);
    Eigen::VectorXd targetyawVelocity = Eigen::VectorXd::Zero(2);

    pinocchio::centerOfMass(model_IK, data_IK, q_IK, qd_IK, true);
    Eigen::Vector3d com_base_qref;
    com_base_qref = data_IK.com[0];

    Eigen::Matrix<double, 3, 3> torso_rotationmatrix;
    if (consider_torso)
    {
        torso_rotationmatrix = utilityHLQ::RPY2ROT(torso_input[0], torso_input[1], 0.0);
    }
    else
    {
        torso_rotationmatrix = utilityHLQ::RPY2ROT(torso_input[0] * 0, torso_input[1] * 0, 0.0);
    }

    // targetPosition << torso_rotationmatrix.transpose() * footState_input.block<3, 1>(0, 0) + com_base_qref,
    //     torso_rotationmatrix.transpose() * footState_input.block<3, 1>(3, 0) + com_base_qref;
    // targetVelocity << torso_rotationmatrix.transpose() * footStateV_input.block<3, 1>(0, 0),
    //     torso_rotationmatrix.transpose() * footStateV_input.block<3, 1>(3, 0);

    targetPosition << torso_rotationmatrix.transpose() * footState_input.block<3, 1>(0, 0),
        torso_rotationmatrix.transpose() * footState_input.block<3, 1>(3, 0);
    targetVelocity << torso_rotationmatrix.transpose() * footStateV_input.block<3, 1>(0, 0),
        torso_rotationmatrix.transpose() * footStateV_input.block<3, 1>(3, 0);

    targetyawVelocity << 0.0, 0.0;
    Eigen::VectorXd angleAnkle = Eigen::VectorXd::Zero(2);
    ikcalculate.getikResult(InverseKinematic, targetPosition, targetVelocity,
                            targetyawVelocity, Time_step);

    InverseKinematic.RLeg.Joint_pos(4) = -torso_input[1] - InverseKinematic.RLeg.Joint_pos(0) - InverseKinematic.RLeg.Joint_pos(3);
    InverseKinematic.RLeg.Joint_pos(5) = -torso_input[0] - InverseKinematic.RLeg.Joint_pos(1) * 0;
    InverseKinematic.LLeg.Joint_pos(4) = -torso_input[1] - InverseKinematic.LLeg.Joint_pos(0) - InverseKinematic.LLeg.Joint_pos(3);
    InverseKinematic.LLeg.Joint_pos(5) = -torso_input[0] - InverseKinematic.LLeg.Joint_pos(1) * 0;

    // std::cout << "\n"
    //           << " torso_input[0]"
    //           << torso_input[0] << "\n"
    //           << std::endl;

    jointAngel_output.block<6, 1>(0, 0) = InverseKinematic.RLeg.Joint_pos;
    jointAngel_output.block<6, 1>(6, 0) = InverseKinematic.LLeg.Joint_pos;
    jointAngelV_output.block<6, 1>(0, 0) = InverseKinematic.RLeg.Joint_vel;
    jointAngelV_output.block<6, 1>(6, 0) = InverseKinematic.LLeg.Joint_vel;

    footState_output = footState_input;
    footStateV_output = footStateV_input;
}
