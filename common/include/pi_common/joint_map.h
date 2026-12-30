// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace pi_common
{

/**
 * @brief Motor-space <-> robot-space joint mapping configuration.
 *        Strict fail-fast loading: throws std::runtime_error if config or required fields are missing.
 */
struct JointMapConfig
{
    int numJoints{0};
    std::vector<int> mapIndex;
    std::vector<int> motorDirection;

    static JointMapConfig loadFromConfig(const std::string& path);
    void validate() const;
    bool validateMotorCount(size_t motorCount, std::string* errOut = nullptr) const;

    double applyDirection(int rbtIdx, double val) const { return val * motorDirection[static_cast<size_t>(rbtIdx)]; }
    double motorToRobotPos(int rbtIdx, double qMtr) const { return applyDirection(rbtIdx, qMtr); }
    double motorToRobotVel(int rbtIdx, double dqMtr) const { return applyDirection(rbtIdx, dqMtr); }
    double motorToRobotTorque(int rbtIdx, double tauMtr) const { return applyDirection(rbtIdx, tauMtr); }
    double robotToMotorPos(int rbtIdx, double qRbt) const { return applyDirection(rbtIdx, qRbt); }
    double robotToMotorVel(int rbtIdx, double dqRbt) const { return applyDirection(rbtIdx, dqRbt); }
    double robotToMotorTorque(int rbtIdx, double tauRbt) const { return applyDirection(rbtIdx, tauRbt); }
};

} // namespace pi_common
