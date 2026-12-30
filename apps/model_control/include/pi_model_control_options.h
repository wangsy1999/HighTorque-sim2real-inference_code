// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <string>

namespace pi_model_control
{

enum class Mode { Control = 0, ReadOnly, CheckController, CheckJoystick, Help };

struct Options
{
    Mode mode{Mode::Control};
    std::string program;
    std::string configFile;
    std::string joyDeviceOverride;
    bool hasDryRunOverride{false};
    bool dryRunOverride{true};
    bool lockDryRun{false};
    bool noKeyboard{false};
    bool noJoystick{false};
};

Options parseOptions(int argc, char** argv);
void printUsage(const std::string& program);

} // namespace pi_model_control
