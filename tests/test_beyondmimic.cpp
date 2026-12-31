// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_beyondmimic_controller.h"
#include "pi_beyondmimic_options.h"
#include "pi_beyondmimic_policy.h"

#include <cmath>
#include <cstdio>
#include <memory>
#include <string>
#include <vector>

namespace
{

int g_failures = 0;

#define CHECK(cond, msg)                                                           \
    do                                                                             \
    {                                                                              \
        if (!(cond))                                                               \
        {                                                                          \
            std::fprintf(stderr, "[FAIL] %s:%d: %s\n", __FILE__, __LINE__, msg);   \
            ++g_failures;                                                          \
        }                                                                          \
    } while (0)

void testMotionAndConfig()
{
    const auto cfg = pi_beyondmimic::BeyondMimicConfig::loadFromFile(
        "apps/beyondmimic/config/pi_plus_beyondmimic.json");
    CHECK(cfg.numActions == 20 && cfg.totalObsDim() == 109, "20-DoF / 109-dim obs");
    CHECK(std::abs(cfg.rlCtrlFreq - 50.0) < 1e-6, "rl_ctrl_freq == 50 Hz");
    CHECK(std::abs(cfg.actionScale[0] - 0.09375) < 1e-9, "leg action_scale == 0.09375");
    CHECK(std::abs(cfg.actionScale[1] - (0.25 * 20.0 / 30.0)) < 1e-9, "arm action_scale == 1/6");
    CHECK(std::abs(cfg.actionScale[16] - 0.125) < 1e-9, "ankle action_scale == 0.125");
    CHECK(std::abs(cfg.urdfOffset[1] - 1.57) < 1e-9 && std::abs(cfg.urdfOffset[5] + 1.57) < 1e-9 &&
              std::abs(cfg.urdfOffset[7] - 1.57) < 1e-9,
          "pi_plus hardware urdf_offset loaded for shoulder pitch/roll");
    CHECK(cfg.auxHoldJoints.size() == 2 && cfg.auxHoldJoints[0].motorIndex == 20 &&
              cfg.auxHoldJoints[1].motorIndex == 21,
          "head yaw/pitch aux_hold_joints loaded");

    const auto clip = pi_beyondmimic::MotionClip::loadFromFile(cfg.motionPath);
    CHECK(clip.numFrames == 604 && clip.numJoints == 20 && std::abs(clip.fps - 50.0f) < 1e-4f,
          "pi_plus_kungfu.bmotion header matches 604x20@50Hz");

    pi_beyondmimic::BeyondMimicCore core(cfg, clip);
    core.updateImu(1.0, 0.0, 0.0, 0.0, 0.5, -0.25, 0.1);
    core.updateJointState(core.standingPose(), std::vector<double>(20, 0.0));

    std::vector<float> captured;
    const auto out = core.step([&](const float* obs, int os, float* act, int as) {
        captured.assign(obs, obs + os);
        for (int i = 0; i < as; ++i) act[i] = 0.0f;
        return true;
    });
    CHECK(out.ok && captured.size() == 109 && out.frameIndex == 0, "first step valid");
    CHECK(std::abs(captured[46] - 0.5f) < 1e-5f && std::abs(captured[47] + 0.25f) < 1e-5f,
          "ang_vel placed at obs[46..48]");
    CHECK(std::abs(out.targetRbtPos[0] - (-0.25)) < 1e-6, "zero action holds default pose");
    CHECK(core.currentFrame() == 1, "frame index incremented");
}

void testCheckPolicyEndToEnd()
{
    class MockBackend final : public pi_common::PolicyBackend
    {
    public:
        bool load(const std::string&, int obsDim, int actDim, std::string*) override
        {
            return obsDim == 109 && actDim == 20;
        }
        bool infer(const float*, int obsSize, float* rawOut, int actSize) override
        {
            if (obsSize != 109 || actSize != 20) return false;
            for (int i = 0; i < actSize; ++i) rawOut[i] = 0.1f;
            return true;
        }
        void release() override {}
        const char* backendName() const override { return "Mock"; }
    };

    pi_beyondmimic::Options opts;
    opts.mode = pi_beyondmimic::Mode::CheckPolicy;
    opts.configFile = "apps/beyondmimic/config/pi_plus_beyondmimic.json";
    CHECK(pi_beyondmimic::runController(opts, std::make_unique<MockBackend>()) == 0,
          "runController(CheckPolicy) passes with MockBackend");
}

} // namespace

int main()
{
    testMotionAndConfig();
    testCheckPolicyEndToEnd();
    if (g_failures == 0)
    {
        std::printf("ALL BEYONDMIMIC C++ TESTS PASSED!\n");
        return 0;
    }
    std::fprintf(stderr, "%d test(s) FAILED!\n", g_failures);
    return 1;
}
