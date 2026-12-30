// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_model_control_controller.h"
#include "pi_model_control_options.h"

#include <exception>
#include <iostream>

int main(int argc, char** argv)
{
    try
    {
        const auto options = pi_model_control::parseOptions(argc, argv);
        if (options.mode == pi_model_control::Mode::Help)
        {
            pi_model_control::printUsage(options.program);
            return 0;
        }
        return pi_model_control::runController(options);
    }
    catch (const std::exception& error)
    {
        std::cerr << "Error: " << error.what() << '\n';
        return 1;
    }
}
