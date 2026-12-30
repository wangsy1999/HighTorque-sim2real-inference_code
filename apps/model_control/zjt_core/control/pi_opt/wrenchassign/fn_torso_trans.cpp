// Copyright (c) 2026 Jintao Zhang
// Author: Jintao Zhang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "control/pi_opt/wrenchassign/fn_torso_trans.hpp"

fn_torso_trans::fn_torso_trans()
{
}

fn_torso_trans::~fn_torso_trans()
{
}

Eigen::Matrix<double, 6, 1> fn_torso_trans::wrenchopt(
    const Eigen::Matrix<double, 6, 1> &wrenchNet,
    const Eigen::Vector3d &footPosition,
    bool supportRight)
{
    // 上身 wrench 转换到足端参考点：
    // F_foot = F_torso
    // tau_foot = tau_torso - (p_foot - p_torso) x F_torso
    Eigen::Matrix<double, 6, 1> footWrench = wrenchNet;
    footWrench.tail<3>() -= footPosition.cross(wrenchNet.head<3>());

    return wrenchQP_.getwrenchResult(footWrench, supportRight);
}
