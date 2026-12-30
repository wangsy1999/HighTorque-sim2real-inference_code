// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_locomotion_controller.h"
#include "pi_locomotion_options.h"

#include <exception>
#include <iostream>

int main(int argc, char** argv)
{
    try
    {
        const auto options = pi_locomotion::parseOptions(argc, argv);
        if (options.mode == pi_locomotion::Mode::Help)
        {
            pi_locomotion::printUsage(options.program);
            return 0;
        }
        return pi_locomotion::runController(options);
    }
    catch (const std::exception& error)
    {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }
}
