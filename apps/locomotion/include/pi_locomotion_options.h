#pragma once

#include "pi_common/udp_transport.h"

#include <cstdint>
#include <string>

namespace pi_locomotion
{

enum class Mode { Control = 0, ReadOnly, CheckPolicy, CheckJoystick, Help };

struct Options
{
    Mode mode{Mode::Control};
    std::string program;
    std::string configFile;
    std::string robotParamFile;
    std::string policyPathOverride;
    std::string imuSource{"auto"};
    std::string imuPort{"/dev/ttyS7"};
    uint32_t imuBaudrate{460800};
    std::string joyDevice{"/dev/input/js0"};
    bool enableJoystick{true};
    bool hasDryRunOverride{false}, dryRunOverride{true};
    bool hasAllowRealOverride{false}, allowRealOverride{true};
    bool hasAutoDryRunOverride{false}, autoDryRunOverride{false};
    bool hasKeyboardOverride{false}, keyboardOverride{true};
    double resetDurationOverride{-1.0};
    std::string monitorHost{"127.0.0.1"};
    uint16_t monitorPort{pi_common::kDefaultMonitorUdpPort};
    uint16_t cmdPort{pi_common::kDefaultCmdUdpPort};
    uint16_t imuUdpPort{pi_common::kDefaultImuUdpPort};
    uint16_t busCtrlPort{pi_common::kDefaultBusCtrlUdpPort};
};

Options parseOptions(int argc, char** argv);
void printUsage(const std::string& program);

} // namespace pi_locomotion
