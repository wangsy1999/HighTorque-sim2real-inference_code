// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "control/pi_opt/dynamics/wbcAPI.hpp"

#include "control/utilityHLQ/utilityHLQ.hpp"

fn_wbc_trans::fn_wbc_trans(const std::string &urdf_path)
{
    if (!urdf_path.empty())
    {
        urdf_file_WBC = urdf_path;
    }
    zjt_urdf::buildModel(urdf_file_WBC, model_);
    data_ = pinocchio::Data(model_);

    q_.setZero(model_.nq);
    qd_.setZero(model_.nv);
    qdd_.setZero(model_.nv);

    Rfoot_contact_id_ = model_.getFrameId("Rfootr");
    Lfoot_contact_id_ = model_.getFrameId("Lfootr");
    rfoot_joint_id_ = model_.getJointId("rfootpitch");
    lfoot_joint_id_ = model_.getJointId("lfootpitch");

    J_contact_.setZero(6, model_.nv);
    Jdot_contact_.setZero(6, model_.nv);
    J_Rfoot_joint_.setZero(6, model_.nv);
    J_Lfoot_joint_.setZero(6, model_.nv);
    Jdot_Rfoot_joint_.setZero(6, model_.nv);
    Jdot_Lfoot_joint_.setZero(6, model_.nv);
    J_com_.setZero(3, model_.nv);
    Jdot_com_dq_.setZero(3, model_.nv);

    const double jointPD[3][6] = {
        {1, 1, 1, 1, 1, 1},
        {0.5, 0.5, 0.5, 0.5, 0.5, 0.5},
        {0, 0, 0, 0, 0, 0}};
    const double torsoPD[3][3] = {
        {55, 55, 0},
        {10, 10, 15},
        {0, 0, 0}};
    const double centroidPD[3][3] = {
        {90, 90, 90},
        {18, 18, 18},
        {0, 0, 0}};
    const double footPD[3][3] = {
        {45, 45, 45},
        {3, 3, 3},
        {0, 0, 0}};

    for (int i = 0; i < 6; ++i)
    {
        wbc_jointfeedforwardLegPD[i].setPDParamter(
            jointPD[0][i], jointPD[1][i], jointPD[2][i]);
    }
    for (int i = 0; i < 3; ++i)
    {
        wbc_torsoPD[i].setPDParamter(
            torsoPD[0][i], torsoPD[1][i], torsoPD[2][i]);
        wbc_centroidPD[i].setPDParamter(
            centroidPD[0][i], centroidPD[1][i], centroidPD[2][i]);
        wbc_foot_endPD[i].setPDParamter(
            footPD[0][i], footPD[1][i], footPD[2][i]);
    }
}

fn_wbc_trans::~fn_wbc_trans()
{
}

void fn_wbc_trans::calculate_wbc_torque()
{

    // 1. PD references for joint, CoM, torso, and foot-end accelerations.
    Eigen::Matrix<double, 12, 1> ref_jointAcc = Eigen::Matrix<double, 12, 1>::Zero();
    for (int k = 0; k < 6; ++k)
    {
        ref_jointAcc(k) = wbc_jointfeedforwardLegPD[k].getPDControlValue(
            ref_jointAngel_input(k), act_jointAngel_input(k),
            ref_jointAngelV_input(k), act_jointAngelV_input(k));
        ref_jointAcc(k + 6) = wbc_jointfeedforwardLegPD[k].getPDControlValue(
            ref_jointAngel_input(k + 6), act_jointAngel_input(k + 6),
            ref_jointAngelV_input(k + 6), act_jointAngelV_input(k + 6));
    }

    // Interface order is right 6, left 6; Pinocchio qdd order is left 6, right 6.
    Eigen::Matrix<double, 12, 1> ref_jointAcc_pin = Eigen::Matrix<double, 12, 1>::Zero();
    ref_jointAcc_pin << ref_jointAcc.block<6, 1>(6, 0),
        ref_jointAcc.block<6, 1>(0, 0);

    Eigen::Matrix<double, 3, 1> ref_centroidAcc = Eigen::Matrix<double, 3, 1>::Zero();
    for (int k = 0; k < 3; ++k)
    {
        ref_centroidAcc(k) = wbc_centroidPD[k].getPDControlValue(
            ref_centriodPos_input(k), act_centriodPos_input(k),
            ref_centriodVel_input(k), act_centriodVel_input(k));
    }

    Eigen::Matrix<double, 3, 1> ref_torsoAcc = Eigen::Matrix<double, 3, 1>::Zero();
    for (int k = 0; k < 3; ++k)
    {
        ref_torsoAcc(k) = wbc_torsoPD[k].getPDControlValue(
            ref_torsoAngle_input(3 + k), act_torsoAngle_input(3 + k),
            ref_torsoAngleV_input(3 + k), act_torsoAngleV_input(3 + k));
    }

    Eigen::Matrix<double, 6, 1> ref_footAcc = Eigen::Matrix<double, 6, 1>::Zero();
    for (int k = 0; k < 3; ++k)
    {
        ref_footAcc(k) = wbc_foot_endPD[k].getPDControlValue(
            ref_footPos_input(k), act_footPos_input(k),
            ref_footVel_input(k), act_footVel_input(k));
        ref_footAcc(k + 3) = wbc_foot_endPD[k].getPDControlValue(
            ref_footPos_input(k + 3), act_footPos_input(k + 3),
            ref_footVel_input(k + 3), act_footVel_input(k + 3));
    }

    // 2. Floating-base model. Pinocchio joint order is left leg first, right leg second.
    q_.setZero();
    q_.block<3, 1>(0, 0) << act_torsoAngle_input(0), act_torsoAngle_input(1), act_torsoAngle_input(2);
    q_.block<4, 1>(3, 0) = utilityHLQ::RPY2QUAT(
        act_torsoAngle_input(3), act_torsoAngle_input(4), act_torsoAngle_input(5));
    q_.block<6, 1>(7, 0) = act_jointAngel_input.block<6, 1>(6, 0);  // left
    q_.block<6, 1>(13, 0) = act_jointAngel_input.block<6, 1>(0, 0); // right

    qd_.setZero();
    qd_.block<3, 1>(0, 0) =
        act_torsoAngleV_input.block<3, 1>(0, 0); // body linear velocity
    qd_.block<3, 1>(3, 0) =
        act_torsoAngleV_input.block<3, 1>(3, 0); // body angular velocity
    qd_.block<6, 1>(6, 0) =
        act_jointAngelV_input.block<6, 1>(6, 0); // left
    qd_.block<6, 1>(12, 0) =
        act_jointAngelV_input.block<6, 1>(0, 0); // right

    qdd_.setZero();
    Eigen::MatrixXd M = pinocchio::crba(model_, data_, q_);
    for (int row = 0; row < model_.nv; ++row)
    {
        for (int col = 0; col < row; ++col)
        {
            M(row, col) = M(col, row);
        }
    }
    const Eigen::VectorXd N =
        pinocchio::rnea(model_, data_, q_, qd_, qdd_);

    // 3. Kinematics, Jacobians, CoM drift, and contact drift.
    pinocchio::forwardKinematics(model_, data_, q_, qd_);
    pinocchio::updateFramePlacements(model_, data_);
    pinocchio::computeJointJacobians(model_, data_, q_);
    pinocchio::computeJointJacobiansTimeVariation(model_, data_, q_, qd_);

    pinocchio::getFrameJacobian(
        model_, data_, Rfoot_contact_id_,
        pinocchio::LOCAL, J_contact_);
    pinocchio::getFrameJacobianTimeVariation(
        model_, data_, Rfoot_contact_id_,
        pinocchio::LOCAL, Jdot_contact_);

    // Foot point Jacobians for CoM/Swing tasks, same as the IK point Jacobians.
    pinocchio::getJointJacobian(
        model_, data_, rfoot_joint_id_,
        pinocchio::LOCAL_WORLD_ALIGNED, J_Rfoot_joint_);
    pinocchio::getJointJacobianTimeVariation(
        model_, data_, rfoot_joint_id_,
        pinocchio::LOCAL_WORLD_ALIGNED, Jdot_Rfoot_joint_);

    pinocchio::getJointJacobian(
        model_, data_, lfoot_joint_id_,
        pinocchio::LOCAL_WORLD_ALIGNED, J_Lfoot_joint_);
    pinocchio::getJointJacobianTimeVariation(
        model_, data_, lfoot_joint_id_,
        pinocchio::LOCAL_WORLD_ALIGNED, Jdot_Lfoot_joint_);

    pinocchio::centerOfMass(model_, data_, q_, qd_, true);
    pinocchio::jacobianCenterOfMass(model_, data_, q_, true);
    pinocchio::getCenterOfMassVelocityDerivatives(
        model_, data_, Jdot_com_dq_);

    J_com_ = data_.Jcom;
    const Eigen::Vector3d Jdot_com_qd = Jdot_com_dq_ * qd_;
    const Eigen::Matrix<double, 3, 1> Jdot_Rfoot_qd =
        Jdot_Rfoot_joint_.block<3, 18>(0, 0) * qd_;
    const Eigen::Matrix<double, 3, 1> Jdot_Lfoot_qd =
        Jdot_Lfoot_joint_.block<3, 18>(0, 0) * qd_;

    // CoM relative to right foot (Rfootp).
    solver_state.Jct = J_com_ - J_Rfoot_joint_.block<3, 18>(0, 0);
    solver_state.Jctdotqdot = Jdot_com_qd - Jdot_Rfoot_qd;

    // Left swing foot relative to CoM.
    solver_state.Jee = J_Lfoot_joint_.block<3, 18>(0, 0);
    solver_state.Jeedotqdot = Jdot_Lfoot_qd;

    solver_state.M = M;
    solver_state.N = N;
    solver_state.J_contact = J_contact_;
    solver_state.J_contact_dotqdot = Jdot_contact_ * qd_;

    solver_state.ref_centroid_Acc = ref_centroidAcc;
    solver_state.ref_foot_Acc = ref_footAcc.block<3, 1>(3, 0);
    solver_state.ref_joint_Acc = ref_jointAcc_pin;
    solver_state.ref_torso_Acc = ref_torsoAcc;
    const Eigen::Matrix3d Rfoot = data_.oMf[Rfoot_contact_id_].rotation();
    solver_state.ref_force =
        Rfoot.transpose() * ref_Forece_input.block<3, 1>(0, 0);

    // 4. Solve WBC QP and extract joint torque.
    calculatewbc.getwbcResult1(solver_state);
    const Eigen::Matrix<double, 12, 1> tau_pin =
        calculatewbc.xResult.block<12, 1>(18, 0);
    const Eigen::Matrix<double, 12, 1> jointAcc_pin =
        calculatewbc.xResult.block<12, 1>(6, 0);

    // Convert Pinocchio left/right order back to the interface right/left order.
    tau_output << tau_pin.block<6, 1>(6, 0), tau_pin.block<6, 1>(0, 0);
    jointAngelA_output << jointAcc_pin.block<6, 1>(6, 0),
        jointAcc_pin.block<6, 1>(0, 0);
    Forece_output = calculatewbc.xResult.block<6, 1>(30, 0);
}
