// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "control/pi_opt/dynamics/wbcAPI.hpp"

#include <iostream>

wbcQP::wbcQP()
{
    xResult.resize(kStateDim);
    xResult.setZero();

    // Variables: qdd[0:18], tau[18:30], right-foot wrench[30:36].
    qdd_select.setZero();
    qdd_select.block<18, 18>(0, 0) = Eigen::Matrix<double, 18, 18>::Identity();

    tau_select.setZero();
    tau_select.block<12, 12>(6, 18) = Eigen::Matrix<double, 12, 12>::Identity();

    force_select.setZero();
    force_select.block<6, 6>(0, 30) = Eigen::Matrix<double, 6, 6>::Identity();

    // Objective weights. The force reference is currently unused; force is solved
    // from the floating-base dynamics and the right-foot contact constraint.
    W1.resize(3);
    W1.diagonal() << 5.0, 5.0, 5.0;
    W2.resize(3);
    W2.diagonal() << 20.0, 20.0, 20.0;
    W3.resize(3);
    W3.diagonal() << 1.0, 1.0, 1.0;
    W4.resize(3);
    W4.diagonal() << 100.0, 100.0, 100.0;
    W5.resize(12);
    W5.diagonal() << 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0;
    W6.resize(12);
    W6.diagonal() << 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01, 0.01;
    W7.resize(6);
    W7.diagonal() << 0.01, 0.01, 0.01, 0.01, 0.01, 0.01;
    W8.resize(18);
    W8.diagonal() << 0.01, 0.01, 0.01, 0.01, 0.01, 0.01,
        0.01, 0.01, 0.01, 0.01, 0.01, 0.01,
        0.01, 0.01, 0.01, 0.01, 0.01, 0.01;

    M1.resize(3, kStateDim);
    M1.setZero();
    M1.block<3, 3>(0, 30) = Eigen::Matrix<double, 3, 3>::Identity();
    b1.resize(3);
    b1.setZero();

    M2.resize(3, kStateDim);
    M2.setZero();
    M2.block<3, 3>(0, 3) = Eigen::Matrix<double, 3, 3>::Identity();
    b2.resize(3);
    b2.setZero();

    M3.resize(3, kStateDim);
    M3.setZero();
    b3.resize(3);
    b3.setZero();

    M4.resize(3, kStateDim);
    M4.setZero();
    b4.resize(3);
    b4.setZero();

    M5.resize(12, kStateDim);
    M5.setZero();
    M5.block<12, 12>(0, 6) = Eigen::Matrix<double, 12, 12>::Identity();
    b5.resize(12);
    b5.setZero();

    M6.resize(12, kStateDim);
    M6.setZero();
    M6.block<12, 12>(0, 18) = Eigen::Matrix<double, 12, 12>::Identity();
    b6.resize(12);
    b6.setZero();

    M7.resize(6, kStateDim);
    M7.setZero();
    M7 = force_select;
    b7.resize(6);
    b7.setZero();

    M8.resize(18, kStateDim);
    M8.setZero();
    M8 = qdd_select;
    b8.resize(18);
    b8.setZero();

    Aeq_dyn.resize(18, kStateDim);
    Aeq_dyn.setZero();
    beq_dyn.resize(18);
    beq_dyn.setZero();
    Aeq_contact.resize(6, kStateDim);
    Aeq_contact.setZero();
    beq_contact.resize(6);
    beq_contact.setZero();

    // Right-foot contact constraints in the Rfootr frame:
    // friction cone, Fz >= 0, and CoP inside the foot support box.
    Aineq.resize(9, kStateDim);
    Aineq.setZero();
    Aineq.block<1, 3>(0, 30) << 0.0, 0.0, -1.0;
    Aineq.block<1, 3>(1, 30) << 1.0, 0.0, -kFrictionMu;
    Aineq.block<1, 3>(2, 30) << -1.0, 0.0, -kFrictionMu;
    Aineq.block<1, 3>(3, 30) << 0.0, 1.0, -kFrictionMu;
    Aineq.block<1, 3>(4, 30) << 0.0, -1.0, -kFrictionMu;

    // CoP bounds:
    // x_cop = (kFootZ*Fx - tau_y) / Fz
    // y_cop = (tau_x + kFootZ*Fy) / Fz
    Aineq.block<4, 6>(5, 30) << -kFootZ, 0.0, kFootXMin, 0.0, 1.0, 0.0,
        kFootZ, 0.0, -kFootXMax, 0.0, -1.0, 0.0,
        0.0, -kFootZ, kFootYMin, -1.0, 0.0, 0.0,
        0.0, kFootZ, -kFootYMax, 1.0, 0.0, 0.0;
    bineq.resize(9);
    bineq.setZero();

    // Initial registration, same style as the IK QP constructor.
    // The actual values are refreshed in getwbcResult1() every control cycle.
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo111>(M1, b1, W1);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo111>(M2, b2, W2);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo111>(M3, b3, W3);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo111>(M4, b4, W4);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo111>(M5, b5, W5);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo111>(M6, b6, W6);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo111>(M7, b7, W7);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo111>(M8, b8, W8);
    wbcqpSolver.setInequationConstraint<hlqGeneralQPForm::mo111>(Aineq, bineq);
    wbcqpSolver.setEquationConstraint<hlqGeneralQPForm::mo111>(Aeq_dyn, beq_dyn);
    wbcqpSolver.setEquationConstraint<hlqGeneralQPForm::mo111>(Aeq_contact, beq_contact);
    wbcqpSolver.clearNumTimer();
}

wbcQP::~wbcQP()
{
}

void wbcQP::getwbcResult1(wbc_para &wbc)
{
    // Reference acceleration objectives.
    b1 = wbc.ref_force;
    b2 = wbc.ref_torso_Acc;

    M3.setZero();
    M3 = wbc.Jee * qdd_select;
    b3 = wbc.ref_foot_Acc - wbc.Jeedotqdot;

    M4.setZero();
    M4 = wbc.Jct * qdd_select;
    b4 = wbc.ref_centroid_Acc - wbc.Jctdotqdot;

    b5 = wbc.ref_joint_Acc;

    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo110>(M1, b1, W1);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo110>(M2, b2, W2);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo110>(M3, b3, W3);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo110>(M4, b4, W4);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo110>(M5, b5, W5);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo110>(M6, b6, W6);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo110>(M7, b7, W7);
    wbcqpSolver.setObjectFuncParam<hlqGeneralQPForm::mo110>(M8, b8, W8);

    // Floating-base dynamics:
    // M*qdd + N = S^T*tau + Jc^T*F
    Aeq_dyn.setZero();
    Aeq_dyn = wbc.M * qdd_select - tau_select - wbc.J_contact.transpose() * force_select;
    beq_dyn = -wbc.N;

    // Right foot acceleration is zero: Jc*qdd + Jc_dot*qd = 0.
    Aeq_contact.setZero();
    Aeq_contact = wbc.J_contact * qdd_select;
    beq_contact = -wbc.J_contact_dotqdot;

    wbcqpSolver.setEquationConstraint<hlqGeneralQPForm::mo110>(Aeq_dyn, beq_dyn);
    wbcqpSolver.setEquationConstraint<hlqGeneralQPForm::mo110>(Aeq_contact, beq_contact);
    wbcqpSolver.setInequationConstraint<hlqGeneralQPForm::mo110>(Aineq, bineq);

    const bool ok = wbcqpSolver.quadprogSolver();
    if (ok && wbcqpSolver.qpState.allFinite())
    {
        xResult = wbcqpSolver.qpState;
    }
    else
    {
        static int warn_cnt = 0;
        if (warn_cnt++ < 5)
            std::cout << "[wbcQP] quadprog failed (ok=" << ok << ")" << std::endl;
    }
}
