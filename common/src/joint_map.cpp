#include "pi_common/joint_map.h"
#include "pi_common/config_utils.h"
#include "pi_common/control_safety.h"

#include <stdexcept>
#include <yaml-cpp/yaml.h>

namespace pi_common
{

JointMapConfig JointMapConfig::loadFromConfig(const std::string& path)
{
    if (path.empty()) throw std::runtime_error("Config path is empty");
    const YAML::Node root = YAML::LoadFile(path);

    JointMapConfig cfg;
    cfg.numJoints = requireScalar<int>(root, "num_actions", path);
    if (cfg.numJoints <= 0) throw std::runtime_error("num_actions must be positive in " + path);

    const size_t n = static_cast<size_t>(cfg.numJoints);
    const YAML::Node hw = requireNode(root, "hardware", path);
    cfg.mapIndex       = requireVec<int>(hw, "map_index", n, path);
    cfg.motorDirection = requireVec<int>(hw, "motor_direction", n, path);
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

double JointMapConfig::motorToRobotPos(int i, double q) const { return q * motorDirection[static_cast<size_t>(i)]; }
double JointMapConfig::motorToRobotVel(int i, double dq) const { return dq * motorDirection[static_cast<size_t>(i)]; }
double JointMapConfig::motorToRobotTorque(int i, double tau) const { return tau * motorDirection[static_cast<size_t>(i)]; }
double JointMapConfig::robotToMotorPos(int i, double q) const { return q * motorDirection[static_cast<size_t>(i)]; }

} // namespace pi_common
