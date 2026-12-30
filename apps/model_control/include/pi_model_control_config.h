// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace pi_model_control
{

struct ModelControlConfig
{
    int numActions{12};
    double controlFreq{250.0};
    double pdCtrlFreq{500.0};
    std::string urdfPath;

    bool mitJointPd{false};
    bool lowLevelPdEnable{false};
    std::vector<double> lowLevelKp;
    std::vector<double> lowLevelKd;
    std::vector<double> torqueLimit;

    double cmdVelXMin{-0.30}, cmdVelXMax{0.40};
    double cmdVelYMin{-0.20}, cmdVelYMax{0.20};
    double cmdVelYawMin{-0.40}, cmdVelYawMax{0.40};

    std::string robotParamPath;
    std::string joyDevice;
    std::vector<int> mapIndex;
    std::vector<int> motorDirection;
    double protectKd{1.0};
    double dampingDuration{0.3};
    double protectionKd{5.0};
    double protectionDuration{0.5};
    bool tiltProtectEnable{true};
    double maxTiltRad{0.80};
    bool faultProtectEnable{false};
    std::vector<double> jointPosLower;
    std::vector<double> jointPosUpper;
    double startupTimeout{10.0};
    double stateTimeout{0.5};

    bool dryRun{true};
    bool allowRealOutput{true};
    bool enableKeyboard{true};
    bool enableJoystick{true};
    bool recordCsv{false};
    std::string csvLogDir{"data_log"};

    std::string monitorHost{"127.0.0.1"};
    uint16_t monitorPort{19870};
    uint16_t cmdPort{19871};
    uint16_t imuUdpPort{19872};
    uint16_t busCtrlPort{19873};

    static ModelControlConfig loadFromFile(const std::string& path);
};

} // namespace pi_model_control
