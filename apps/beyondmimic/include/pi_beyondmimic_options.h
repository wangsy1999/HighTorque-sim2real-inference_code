// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <string>

namespace pi_beyondmimic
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

} // namespace pi_beyondmimic
