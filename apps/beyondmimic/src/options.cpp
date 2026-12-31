// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_beyondmimic_options.h"
#include "pi_common/sys_utils.h"

#include <iostream>
#include <stdexcept>

namespace pi_beyondmimic
{

Options parseOptions(int argc, char** argv)
{
    Options opts;
    opts.program = (argc > 0 && argv[0]) ? argv[0] : "pi_beyondmimic";

    int diagModes = 0;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg(argv[i]);
        auto nextVal = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) throw std::invalid_argument(std::string("Missing value for ") + flag);
            return std::string(argv[++i]);
        };
        if (arg == "-h" || arg == "--help") { opts.mode = Mode::Help; return opts; }
        else if (arg == "--check-policy")   { opts.mode = Mode::CheckPolicy; ++diagModes; }
        else if (arg == "--check-joystick") { opts.mode = Mode::CheckJoystick; ++diagModes; }
        else if (arg == "--read-only")      { opts.mode = Mode::ReadOnly; ++diagModes; }
        else if (arg == "--config")         opts.configFile = nextVal("--config");
        else if (arg == "--joystick" || arg == "--joy-dev") opts.joyDeviceOverride = nextVal("--joystick");
        else if (arg == "--dry-run")        { opts.hasDryRunOverride = true; opts.dryRunOverride = true; }
        else if (arg == "--real")           { opts.hasDryRunOverride = true; opts.dryRunOverride = false; }
        else throw std::invalid_argument("Unknown argument: " + arg);
    }
    if (diagModes > 1) throw std::invalid_argument("Choose only one diagnostic mode");

    if (opts.configFile.empty())
    {
#ifdef PI_BEYONDMIMIC_DEFAULT_CONFIG
        opts.configFile = PI_BEYONDMIMIC_DEFAULT_CONFIG;
#else
        const std::string root = pi_common::findRepoRoot(argc > 0 ? argv[0] : nullptr);
        if (!root.empty()) opts.configFile = root + "/apps/beyondmimic/config/pi_plus_beyondmimic.json";
#endif
    }
    return opts;
}

void printUsage(const std::string& program)
{
    std::cout << "Usage: " << program << " [--config JSON] [--dry-run | --real]\n"
              << "Diagnostic modes: --check-policy | --check-joystick [--joystick DEV] | --read-only\n";
}

} // namespace pi_beyondmimic
