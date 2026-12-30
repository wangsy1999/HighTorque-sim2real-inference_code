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

    double motorToRobotPos(int rbtIdx, double qMtr) const;
    double motorToRobotVel(int rbtIdx, double dqMtr) const;
    double motorToRobotTorque(int rbtIdx, double tauMtr) const;
    double robotToMotorPos(int rbtIdx, double qRbt) const;
};

} // namespace pi_common
