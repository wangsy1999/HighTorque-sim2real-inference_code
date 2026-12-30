#pragma once

#include <cstdint>
#include <string>

namespace pi_locomotion
{

enum class Mode { Control = 0, ReadOnly, CheckPolicy, CheckJoystick, Help };

// CLI options act strictly as optional overrides on top of the JSON config file.
struct Options
{
    Mode mode{Mode::Control};
    std::string program;
    std::string configFile;
    std::string robotParamOverride;
    std::string policyPathOverride;
    std::string imuSourceOverride;
    std::string imuPortOverride;
    uint32_t imuBaudrateOverride{0};
    std::string joyDeviceOverride;
    bool hasJoystickOverride{false}, joystickOverride{true};
    bool hasDryRunOverride{false}, dryRunOverride{true};
    bool hasAllowRealOverride{false}, allowRealOverride{true};
    bool hasAutoDryRunOverride{false}, autoDryRunOverride{false};
    bool hasKeyboardOverride{false}, keyboardOverride{true};
    double resetDurationOverride{-1.0};
    std::string monitorHostOverride;
    uint16_t monitorPortOverride{0};
    uint16_t cmdPortOverride{0};
    uint16_t imuUdpPortOverride{0};
    uint16_t busCtrlPortOverride{0};
};

Options parseOptions(int argc, char** argv);
void printUsage(const std::string& program);

} // namespace pi_locomotion
