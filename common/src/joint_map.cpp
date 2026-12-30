// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_common/joint_map.h"
#include "pi_common/config_utils.h"
#include "pi_common/control_safety.h"

#include <stdexcept>

namespace pi_common
{

JointMapConfig JointMapConfig::loadFromConfig(const std::string& path)
{
    const auto r = ConfigReader::fromFile(path);

    JointMapConfig cfg;
    r.read("num_actions", cfg.numJoints);
    if (cfg.numJoints <= 0) throw std::runtime_error("num_actions must be positive in " + path);

    const size_t n = static_cast<size_t>(cfg.numJoints);
    const auto hw = r.sub("hardware");
    hw.readVec("map_index", cfg.mapIndex, n);
    hw.readVec("motor_direction", cfg.motorDirection, n);
    cfg.validate();
    return cfg;
}

void JointMapConfig::validate() const
{
    if (numJoints <= 0) throw std::runtime_error("JointMapConfig: numJoints must be positive");
    const size_t n = static_cast<size_t>(numJoints);
    if (mapIndex.size() != n || motorDirection.size() != n)
    {
        throw std::runtime_error("JointMapConfig: array sizes do not match numJoints");
    }
    for (int d : motorDirection)
    {
        if (d != 1 && d != -1) throw std::runtime_error("JointMapConfig: motor_direction must be +1 or -1");
    }
}

bool JointMapConfig::validateMotorCount(size_t motorCount, std::string* errOut) const
{
    if (numJoints <= 0 || motorCount < static_cast<size_t>(numJoints))
    {
        if (errOut)
        {
            *errOut = "Detected " + std::to_string(motorCount) +
                      " motors, expected >= " + std::to_string(numJoints);
        }
        return false;
    }
    return validateUniqueIndices(mapIndex, motorCount, errOut);
}

} // namespace pi_common
