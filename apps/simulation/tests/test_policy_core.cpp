// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "pi_locomotion_policy.h"
#include "policy_core_c_api.h"

#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

using namespace pi_locomotion;

#define CHECK(cond, msg)                                                           \
    do                                                                             \
    {                                                                              \
        if (!(cond))                                                               \
        {                                                                          \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg);   \
            return 1;                                                              \
        }                                                                          \
    } while (0)

#define CHECK_NEAR(a, b, tol, msg)                                                 \
    do                                                                             \
    {                                                                              \
        double _va = static_cast<double>(a), _vb = static_cast<double>(b);         \
        if (std::abs(_va - _vb) > (tol))                                           \
        {                                                                          \
            std::fprintf(stderr, "FAIL [%s:%d]: %s (got %.6f, exp %.6f)\n",        \
                         __FILE__, __LINE__, msg, _va, _vb);                       \
            return 1;                                                              \
        }                                                                          \
    } while (0)

int main(int argc, char** argv)
{
    std::string cfgPath = (argc > 1) ? argv[1] : "../locomotion/config/pi_locomotion.json";

    PolicyConfig cfg = PolicyConfig::loadFromFile(cfgPath);
    CHECK(cfg.numActions == 20 && cfg.numSingleObs == 69 && cfg.frameStack == 5 && cfg.totalObsDim() == 345,
          "69x5=345 dimensions");
    CHECK_NEAR(cfg.rlCtrlFreq, 50.0, 1e-6, "rl_ctrl_freq == 50 Hz");
    CHECK_NEAR(cfg.pdCtrlFreq, 500.0, 1e-6, "pd_ctrl_freq == 500 Hz");

    PolicyCore core(cfg);

    // 1. Fail-fast when inference callback is null, fails, or produces NaN
    {
        CHECK(!core.step(nullptr).ok, "step fails fast when inferFn is null");
        auto failInfer = [](const float*, int, float*, int) { return false; };
        CHECK(!core.step(failInfer).ok, "step fails fast when inferFn returns false");
        auto nanInfer = [](const float*, int, float* out, int n) {
            for (int i = 0; i < n; ++i) out[i] = NAN;
            return true;
        };
        CHECK(!core.step(nanInfer).ok, "step fails fast when inferFn outputs NaN");
        core.resetHistory();
    }

    // 2. Projected gravity & tilt protection
    core.updateImu(1.0, 0.0, 0.0, 0.0, 0.5, -0.5, 0.25);
    CHECK_NEAR(core.projectedGravity().z(), -1.0, 1e-9, "upright gz == -1");
    CHECK(!core.isTiltTripped(), "upright not tripped");

    const double half = (60.0 * M_PI / 180.0) * 0.5;
    core.updateImu(std::cos(half), 0.0, std::sin(half), 0.0, 0.0, 0.0, 0.0);
    double tiltRad = 0.0;
    CHECK(core.isTiltTripped(&tiltRad), "60 deg pitch trips tilt protection");
    CHECK_NEAR(tiltRad, 60.0 * M_PI / 180.0, 1e-6, "tilt angle == 60 deg");

    // 3. Pure PolicyCore time-order observation packing & action mapping
    core.updateImu(1.0, 0.0, 0.0, 0.0, 1.0, 2.0, -3.0);
    core.updateJointState(std::vector<double>(20, 0.0), std::vector<double>(20, 0.0));
    core.setCommand(0.4, -0.1, 0.2);

    std::vector<float> capturedObs;
    auto dummyInfer = [&](const float* obs, int obsSize, float* rawOut, int actSize) {
        capturedObs.assign(obs, obs + obsSize);
        for (int i = 0; i < actSize; ++i) rawOut[i] = static_cast<float>(i + 1) * 0.1f;
        return true;
    };
    const auto runRes = core.step(dummyInfer);
    CHECK(runRes.ok && capturedObs.size() == 345, "RUNNING step valid with 345-dim obs");
    for (int t = 0; t < 5; ++t)
    {
        const int base = t * 69;
        CHECK_NEAR(capturedObs[base + 0], 1.0, 1e-5, "time-order ang_vel x backfill");
        CHECK_NEAR(capturedObs[base + 1], 2.0, 1e-5, "time-order ang_vel y backfill");
        CHECK_NEAR(capturedObs[base + 2], -3.0, 1e-5, "time-order ang_vel z backfill");
    }
    CHECK_NEAR(runRes.targetRbtPos[0], -0.25 + 0.1 * 0.25, 1e-6, "policy_to_rbt_map[0] -> rbt[0]");
    CHECK_NEAR(runRes.targetRbtPos[10], -0.25 + 1.1 * 0.25, 1e-6, "policy_to_rbt_map[10] -> rbt[10]");

    // 4. C ABI smoothstep reset -> STANDBY -> RUNNING & PD smoke test
    CHECK(ht_policy_create("") == nullptr && ht_policy_create("/nonexistent.json") == nullptr,
          "C ABI rejects empty/missing config");
    ht_policy_handle_t h = ht_policy_create(cfgPath.c_str());
    CHECK(h != nullptr && ht_policy_num_actions(h) == 20 && ht_policy_obs_dim(h) == 345, "C ABI create");

    double qInit[20], dqInit[20] = {0}, tgtOut[20] = {0};
    for (int i = 0; i < 20; ++i) qInit[i] = 0.2;
    ht_policy_set_sensor(h, qInit, dqInit, 20, 1, 0, 0, 0, 0, 0, 0);
    const double dur = ht_policy_begin_reset(h, 10.0);
    CHECK(dur >= 3.0 && ht_policy_state(h) == 1, "C ABI begin_reset -> RESETTING");

    int hasTgt = 0, done = 0, st = 0;
    CHECK(ht_policy_step(h, 10.0 + 0.5 * dur, nullptr, nullptr, tgtOut, 20, &hasTgt, &done, &st) == 0, "C ABI mid reset");
    CHECK(hasTgt == 1 && done == 0, "mid-reset active");
    CHECK_NEAR(tgtOut[0], 0.5 * (0.2 + (-0.25)), 1e-6, "smoothstep(0.5) midpoint to default_joint_pos[0]=-0.25");

    CHECK(ht_policy_step(h, 10.0 + dur, nullptr, nullptr, tgtOut, 20, &hasTgt, &done, &st) == 0, "C ABI end reset");
    CHECK(done == 1 && st == 2, "end reset -> STANDBY");
    CHECK(ht_policy_toggle_running(h) == 1 && ht_policy_state(h) == 3, "C ABI toggle -> RUNNING");

    double cmdLim[6] = {0};
    CHECK(ht_policy_get_cmd_limits(h, cmdLim) == 6, "C ABI get_cmd_limits");
    CHECK_NEAR(cmdLim[0], -0.50, 1e-6, "cmdLim vx_min");
    CHECK_NEAR(cmdLim[1], 0.50, 1e-6, "cmdLim vx_max");
    ht_policy_destroy(h);

    std::printf("ALL PolicyCore C++ & C ABI tests PASSED!\n");
    return 0;
}
