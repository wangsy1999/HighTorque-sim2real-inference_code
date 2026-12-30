// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#ifndef ZJT_PI_WBC_QPBASED_HPP
#define ZJT_PI_WBC_QPBASED_HPP

#include "hlqGeneralQPForm.hpp"
#include <Eigen/Dense>

struct wbc_para;

// WBC QP variables:
//   x = [qdd(18), tau(12), contact_wrench(6)]
// The right foot has the only contact. The contact wrench is a single 6D wrench.
class wbcQP
{
public:
    wbcQP();
    ~wbcQP();

    Eigen::VectorXd xResult;
    void getwbcResult1(wbc_para &wbc_state);

private:
    static constexpr int kStateDim = 36;

    Eigen::Matrix<double, 18, kStateDim> qdd_select;
    Eigen::Matrix<double, 18, kStateDim> tau_select;
    Eigen::Matrix<double, 6, kStateDim> force_select;

    // Objective blocks: force, torso, swing foot, CoM, joints, tau, wrench, qdd.
    Eigen::MatrixXd M1;
    Eigen::VectorXd b1;
    Eigen::MatrixXd M2;
    Eigen::VectorXd b2;
    Eigen::MatrixXd M3;
    Eigen::VectorXd b3;
    Eigen::MatrixXd M4;
    Eigen::VectorXd b4;
    Eigen::MatrixXd M5;
    Eigen::VectorXd b5;
    Eigen::MatrixXd M6;
    Eigen::VectorXd b6;
    Eigen::MatrixXd M7;
    Eigen::VectorXd b7;
    Eigen::MatrixXd M8;
    Eigen::VectorXd b8;

    Eigen::DiagonalMatrix<double, Eigen::Dynamic> W1;
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> W2;
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> W3;
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> W4;
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> W5;
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> W6;
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> W7;
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> W8;

    Eigen::MatrixXd Aeq_dyn;
    Eigen::VectorXd beq_dyn;
    Eigen::MatrixXd Aeq_contact;
    Eigen::VectorXd beq_contact;

    Eigen::MatrixXd Aineq;
    Eigen::VectorXd bineq;

    // Foot contact geometry in the Rfootr frame, measured from r_ankle_roll_link.STL:
    // X in [-0.136, +0.033], Y in [-0.036, +0.036], Z_sole = -0.048.
    static constexpr double kFootXMin = -0.125;
    static constexpr double kFootXMax = 0.025;
    static constexpr double kFootYMin = -0.028;
    static constexpr double kFootYMax = 0.028;
    static constexpr double kFootZ = -0.048;
    static constexpr double kFrictionMu = 0.5;

    // qdd(18) + tau(12) + wrench(6); 60 objective rows; 24 equality rows;
    // 9 inequality rows: 5 friction/normal + 4 CoP.
    hlqGeneralQPForm::quadprog<int, 36, 60, 24, 9> wbcqpSolver;
};

#endif // ZJT_PI_WBC_QPBASED_HPP
