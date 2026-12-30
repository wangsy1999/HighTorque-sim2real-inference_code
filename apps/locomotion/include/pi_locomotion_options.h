#pragma once

#include <string>

namespace pi_locomotion
{

enum class Mode { Control = 0, ReadOnly, CheckPolicy, CheckJoystick, Help };

struct Options
{
    Mode mode{Mode::Control};
    std::string program;
    std::string configFile;
    std::string joyDeviceOverride;
    bool hasDryRunOverride{false}, dryRunOverride{true};
};

Options parseOptions(int argc, char** argv);
void printUsage(const std::string& program);

} // namespace pi_locomotion
