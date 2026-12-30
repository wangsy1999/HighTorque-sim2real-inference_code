// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "api/zjt_pi_runtime.hpp"
#include "pi_common/imu_feed.h"
#include "pi_common/joint_map.h"
#include "pi_model_control_config.h"
#include "pi_model_control_controller.h"
#include "pi_model_control_options.h"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace
{

int g_failures = 0;

#define CHECK(cond, msg)                                                         \
    do                                                                           \
    {                                                                            \
        if (!(cond))                                                             \
        {                                                                        \
            std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, msg); \
            ++g_failures;                                                        \
        }                                                                        \
    } while (0)

void testJointOrderConversion()
{
    std::vector<double> rbt = {0, 1, 2, 3, 4, 5, 10, 11, 12, 13, 14, 15};
    const auto zjt = pi_model_control::robotToZjtOrder(rbt);
    // ZJT order: [Right 0..5, Left 0..5]
    for (int i = 0; i < 6; ++i)
    {
        CHECK(zjt[static_cast<size_t>(i)] == 10.0 + i, "Right leg maps rbt[6..11] -> zjt[0..5]");
        CHECK(zjt[static_cast<size_t>(6 + i)] == static_cast<double>(i), "Left leg maps rbt[0..5] -> zjt[6..11]");
    }
    const auto back = pi_model_control::zjtToRobotOrder(zjt);
    CHECK(back == rbt, "zjtToRobotOrder(robotToZjtOrder(x)) == x");
}

void testImuFeedRpyAndAccel()
{
    pi_common::ImuFeed feed;
    hightorque_hw::ImuSample s{};
    s.valid = true;
    s.qw = 1.0; s.qx = 0.0; s.qy = 0.0; s.qz = 0.0;
    s.rollRad = 0.12; s.pitchRad = -0.08; s.yawRad = 0.45;
    s.gxRadS = 0.01; s.gyRadS = -0.02; s.gzRadS = 0.03;
    s.axMS2 = 0.2; s.ayMS2 = -0.3; s.azMS2 = 9.79;

    CHECK(feed.ingestSample(s), "ImuFeed accepts valid sample with RPY + accel");
    pi_common::ImuSnapshot snap;
    CHECK(feed.getLatest(snap), "ImuFeed returns latest snapshot");
    CHECK(std::abs(snap.rollRad - 0.12) < 1e-9, "rollRad preserved");
    CHECK(std::abs(snap.pitchRad + 0.08) < 1e-9, "pitchRad preserved");
    CHECK(std::abs(snap.yawRad - 0.45) < 1e-9, "yawRad preserved");
    CHECK(std::abs(snap.axMS2 - 0.2) < 1e-9, "axMS2 preserved");
    CHECK(std::abs(snap.ayMS2 + 0.3) < 1e-9, "ayMS2 preserved");
    CHECK(std::abs(snap.azMS2 - 9.79) < 1e-9, "azMS2 preserved");
}

void testConfigAndJointMap()
{
    const auto cfg = pi_model_control::ModelControlConfig::loadFromFile(
        "apps/model_control/config/pi_model_control.json");
    CHECK(cfg.numActions == 12, "numActions == 12");
    CHECK(cfg.controlFreq > 0.0, "controlFreq > 0");
    CHECK(cfg.pdCtrlFreq > 0.0, "pdCtrlFreq > 0");
    CHECK(cfg.torqueLimit.size() == 12, "torqueLimit has 12 entries");
    CHECK(cfg.jointPosLower.size() == 12 && cfg.jointPosUpper.size() == 12, "joint limits have 12 entries");

    pi_common::JointMapConfig jm{cfg.numActions, cfg.mapIndex, cfg.motorDirection};
    jm.validate();
    CHECK(jm.robotToMotorTorque(0, 5.0) == 5.0 * cfg.motorDirection[0], "robotToMotorTorque applies direction");
    CHECK(jm.robotToMotorVel(6, 2.0) == 2.0 * cfg.motorDirection[6], "robotToMotorVel applies direction");
}

void testAllNonRlModesOffline()
{
    pi_model_control::Options opts;
    opts.mode = pi_model_control::Mode::CheckController;
    opts.configFile = "apps/model_control/config/pi_model_control.json";
    CHECK(pi_model_control::runController(opts) == 0, "Offline CheckController passes all 6 non-RL modes");
}

} // namespace

int main()
{
    testJointOrderConversion();
    testImuFeedRpyAndAccel();
    testConfigAndJointMap();
    testAllNonRlModesOffline();

    if (g_failures > 0)
    {
        std::fprintf(stderr, "test_model_control FAILED with %d failure(s)\n", g_failures);
        return 1;
    }
    std::printf("test_model_control PASSED\n");
    return 0;
}
