// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#ifndef ZJT_PI_TORSO_QP_FORM_HPP
#define ZJT_PI_TORSO_QP_FORM_HPP

#include <Eigen/Dense>

#include "hlqGeneralQPForm.hpp"

// 足端 wrench 分配 QP：
// 优化变量 x = [Fx, Fy, Fz, tau_x, tau_y, tau_z]
// 目标：跟踪参考 wrench、与上次优化结果平滑、正则化
// 约束：摩擦锥、法向力非负、压力中心在脚底接触框内
class wrenchQP
{
public:
    wrenchQP();
    ~wrenchQP();

    Eigen::Matrix<double, 6, 1> getwrenchResult(
        const Eigen::Matrix<double, 6, 1> &wrenchRef,
        bool supportRight);

private:
    // 261103 MJCF 足底接触框 x=[-0.108, 0.056]，y=±0.030 m，预留边距。
    static constexpr double kFootXMin = -0.100;
    static constexpr double kFootXMax = 0.048;
    static constexpr double kFootYMin = -0.028;
    static constexpr double kFootYMax = 0.028;

    // 脚底接触面相对 ankle_roll_link 原点的 z 偏移。
    static constexpr double kFootZ = -0.060;

    // 着地力斜坡：200 Hz 控制下 20 拍约 0.1 s。
    static constexpr int kForceRampSteps = 10;

    // 摩擦系数，按足部接触模型取一个保守值，后续可调。
    static constexpr double kFrictionMu = 0.3;

    // 优化变量 6，目标 18（3 个 6 维目标），等式 0，不等式 9。
    hlqGeneralQPForm::quadprog<int, 6, 18, 0, 9> qpSolver_;

    Eigen::MatrixXd objectiveM_;
    Eigen::VectorXd objectiveB_;
    Eigen::MatrixXd inequalityA_;
    Eigen::VectorXd inequalityB_;

    Eigen::DiagonalMatrix<double, Eigen::Dynamic> weightTrack_;
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> weightSmooth_;
    Eigen::DiagonalMatrix<double, Eigen::Dynamic> weightRegular_;

    Eigen::Matrix<double, 6, 1> previousRight_ =
        Eigen::Matrix<double, 6, 1>::Zero();
    Eigen::Matrix<double, 6, 1> previousLeft_ =
        Eigen::Matrix<double, 6, 1>::Zero();

    int lastSupportSide_ = -1;
    int forceRampStep_ = 0;
};

#endif // ZJT_PI_TORSO_QP_FORM_HPP
