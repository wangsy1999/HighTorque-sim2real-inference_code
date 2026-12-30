// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "control/pi_opt/wrenchassign/torsoQP/torsoQPform.hpp"

#include <algorithm>
#include <iostream>

wrenchQP::wrenchQP()
{
    objectiveM_.resize(6, 6);
    objectiveB_.resize(6);
    inequalityA_.resize(9, 6);
    inequalityB_.resize(9);

    weightTrack_.resize(6);
    weightSmooth_.resize(6);
    weightRegular_.resize(6);

    weightTrack_.diagonal() << 10.0, 10.0, 50.0, 100.0, 100.0, 100.0;
    weightSmooth_.diagonal() << 0.2, 0.2, 0.2, 0.1, 0.1, 0.1;
    weightRegular_.diagonal() << 0.05, 0.05, 0.05, 0.005, 0.005, 0.005;

    inequalityA_.setZero();
    inequalityB_.setZero();

    // Fx <= mu*Fz, -Fx <= mu*Fz, Fy <= mu*Fz, -Fy <= mu*Fz
    inequalityA_.block<4, 6>(0, 0) << 1.0, 0.0, -kFrictionMu, 0.0, 0.0, 0.0,
        -1.0, 0.0, -kFrictionMu, 0.0, 0.0, 0.0,
        0.0, 1.0, -kFrictionMu, 0.0, 0.0, 0.0,
        0.0, -1.0, -kFrictionMu, 0.0, 0.0, 0.0;

    // Fz >= 0  ->  -Fz <= 0
    inequalityA_.block<1, 6>(4, 0) << 0.0, 0.0, -1.0, 0.0, 0.0, 0.0;

    // 脚底接触面相对脚部 frame 有 z 偏移 kFootZ，因此：
    // x_cop = (kFootZ*Fx - tau_y) / Fz
    // y_cop = (tau_x + kFootZ*Fy) / Fz
    // 限制在 [kFootXMin, kFootXMax] 和 [kFootYMin, kFootYMax] 内。
    // 对应的线性不等式为：
    // kFootXMin*Fz - kFootZ*Fx + tau_y <= 0
    // -kFootXMax*Fz + kFootZ*Fx - tau_y <= 0
    // kFootYMin*Fz - tau_x - kFootZ*Fy <= 0
    // -kFootYMax*Fz + tau_x + kFootZ*Fy <= 0
    inequalityA_.block<4, 6>(5, 0) << -kFootZ, 0.0, kFootXMin, 0.0, 1.0, 0.0,
        kFootZ, 0.0, -kFootXMax, 0.0, -1.0, 0.0,
        0.0, -kFootZ, kFootYMin, -1.0, 0.0, 0.0,
        0.0, kFootZ, -kFootYMax, 1.0, 0.0, 0.0;
}

wrenchQP::~wrenchQP()
{
}

Eigen::Matrix<double, 6, 1> wrenchQP::getwrenchResult(
    const Eigen::Matrix<double, 6, 1> &wrenchRef,
    bool supportRight)
{
    Eigen::Matrix<double, 6, 1> &previous =
        supportRight ? previousRight_ : previousLeft_;

    // 支撑脚切换时，重新开始 z 向支撑力斜坡，并清空该脚平滑历史。
    const int currentSupportSide = supportRight ? 1 : 2;
    if (lastSupportSide_ != currentSupportSide)
    {
        lastSupportSide_ = currentSupportSide;
        forceRampStep_ = 0;
        previousRight_.setZero();
        previousLeft_.setZero();
    }
    forceRampStep_ = std::min(forceRampStep_ + 1, kForceRampSteps);
    const double forceRamp =
        static_cast<double>(forceRampStep_) / kForceRampSteps;

    Eigen::Matrix<double, 6, 1> wrenchTarget = wrenchRef;
    wrenchTarget(2) *= forceRamp;

    objectiveM_.setIdentity(6, 6);

    // 1. 跟踪参考 wrench
    objectiveB_ = wrenchTarget;
    qpSolver_.setObjectFuncParam<hlqGeneralQPForm::mo110>(
        objectiveM_, objectiveB_, weightTrack_);

    // 2. 与上次优化 wrench 平滑
    objectiveB_ = previous;
    qpSolver_.setObjectFuncParam<hlqGeneralQPForm::mo110>(
        objectiveM_, objectiveB_, weightSmooth_);

    // 3. wrench 正则化，避免力矩/水平力无意义放大
    objectiveB_.setZero();
    qpSolver_.setObjectFuncParam<hlqGeneralQPForm::mo110>(
        objectiveM_, objectiveB_, weightRegular_);

    // 摩擦锥、法向力非负、压力中心约束。
    qpSolver_.setInequationConstraint<hlqGeneralQPForm::mo110>(
        inequalityA_, inequalityB_);

    if (!qpSolver_.quadprogSolver())
    {
        std::cout << "[wrenchQP] quadprog solve failed, fallback to reference"
                  << std::endl;
        return wrenchRef;
    }

    Eigen::Matrix<double, 6, 1> result = qpSolver_.qpState;
    if (!result.allFinite())
    {
        std::cout << "[wrenchQP] non-finite QP result, fallback to reference"
                  << std::endl;
        return wrenchRef;
    }

    previous = result;
    return result;
}
