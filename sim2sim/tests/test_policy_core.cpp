#include "hightorque_rl_inference/policy_core.h"
#include "hightorque_rl_inference/policy_core_c_api.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using namespace hightorque_rl_inference;

#define CHECK(cond, msg)                                                      \
    do                                                                        \
    {                                                                         \
        if (!(cond))                                                          \
        {                                                                     \
            std::fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, msg); \
            return 1;                                                         \
        }                                                                     \
    } while (0)

#define CHECK_NEAR(a, b, tol, msg)                                            \
    do                                                                        \
    {                                                                         \
        double _va = static_cast<double>(a);                                  \
        double _vb = static_cast<double>(b);                                  \
        if (std::abs(_va - _vb) > (tol))                                      \
        {                                                                     \
            std::fprintf(stderr, "FAIL [%s:%d]: %s (got %.6f, exp %.6f)\n",   \
                         __FILE__, __LINE__, msg, _va, _vb);                  \
            return 1;                                                         \
        }                                                                     \
    } while (0)

int main(int argc, char** argv)
{
    std::string cfgPath =
        (argc > 1) ? argv[1] : "../src/hightorque_rl_inference/config_example.yaml";

    std::string err;
    PolicyConfig cfg = PolicyConfig::loadFromYaml(cfgPath, &err);
    CHECK(err.empty(), "YAML load should succeed without error");
    CHECK(cfg.numActions == 12, "num_actions == 12");
    CHECK(cfg.numSingleObs == 47, "num_single_obs == 47");
    CHECK(cfg.frameStack == 5, "frame_stack == 5");
    CHECK(cfg.totalObsDim() == 235, "total_obs_dim == 235");
    CHECK(cfg.historyOrder == "term", "history_order == term");
    CHECK_NEAR(cfg.rlCtrlFreq, 50.0, 1e-6, "rl_ctrl_freq == 50 Hz");
    CHECK_NEAR(cfg.pdCtrlFreq, 500.0, 1e-6, "pd_ctrl_freq == 500 Hz");

    PolicyCore core(cfg);

    // 1. Verify motor <-> robot round-trip identity
    for (int i = 0; i < cfg.numActions; ++i)
    {
        double qRbt = 0.123 * (i - 5);
        double qMtr = core.robotToMotorPos(i, qRbt);
        double qBack = core.motorToRobotPos(i, qMtr);
        CHECK_NEAR(qBack, qRbt, 1e-12, "motor <-> robot position round-trip");
    }

    // 2. Verify projected gravity & tilt protection
    core.updateImu(1.0, 0.0, 0.0, 0.0, 0.5, -0.5, 0.25);
    CHECK_NEAR(core.projectedGravity().x(), 0.0, 1e-9, "upright gx");
    CHECK_NEAR(core.projectedGravity().y(), 0.0, 1e-9, "upright gy");
    CHECK_NEAR(core.projectedGravity().z(), -1.0, 1e-9, "upright gz");
    CHECK(!core.isTiltTripped(), "upright should not trip tilt");

    // 60 deg pitch -> > 0.80 rad -> must trip
    const double halfAngle = (60.0 * M_PI / 180.0) * 0.5;
    core.updateImu(std::cos(halfAngle), 0.0, std::sin(halfAngle), 0.0, 0.0, 0.0, 0.0);
    double tiltRad = 0.0;
    CHECK(core.isTiltTripped(&tiltRad), "60 deg pitch must trip tilt protection");
    CHECK_NEAR(tiltRad, 60.0 * M_PI / 180.0, 1e-6, "tilt angle == 60 deg");

    // Restore upright
    core.updateImu(1.0, 0.0, 0.0, 0.0, 1.0, 2.0, -3.0);

    // 3. Verify smoothstep reset -> STANDBY -> RUNNING -> term-major observation packing
    std::vector<double> qInit(12, 0.2);
    std::vector<double> dqInit(12, 0.0);
    core.updateJointState(qInit, dqInit);
    double dur = core.beginReset(10.0);
    CHECK(dur >= 3.0, "reset duration >= 3.0s");
    CHECK(core.state() == PolicyState::RESETTING, "state == RESETTING");

    auto midRes = core.step(10.0 + 0.5 * dur, nullptr);
    CHECK(midRes.hasTarget && !midRes.resetCompleted, "mid-reset has target");
    CHECK_NEAR(midRes.targetRbtPos[0], 0.1, 1e-6, "smoothstep(0.5) == 0.5");

    auto endRes = core.step(10.0 + dur, nullptr);
    CHECK(endRes.resetCompleted && endRes.state == PolicyState::STANDBY, "reset completes into STANDBY");
    CHECK_NEAR(endRes.targetRbtPos[0], 0.0, 1e-9, "reset reaches default_dof_pos");

    CHECK(core.toggleRunning() && core.state() == PolicyState::RUNNING, "toggle into RUNNING");
    core.setCommand(0.4, -0.1, 0.2);

    bool inferCalled = false;
    int capturedObsSize = 0;
    std::vector<float> capturedObs;
    auto dummyInfer = [&](const float* obs, int obsSize, float* rawOut, int actSize) {
        inferCalled = true;
        capturedObsSize = obsSize;
        capturedObs.assign(obs, obs + obsSize);
        for (int i = 0; i < actSize; ++i)
        {
            rawOut[i] = static_cast<float>(i + 1) * 0.1f;
        }
        return true;
    };

    auto runRes = core.step(10.0 + dur + 0.02, dummyInfer);
    CHECK(inferCalled && capturedObsSize == 235, "infer callback invoked with 235-dim obs");
    CHECK(runRes.hasTarget && !runRes.nonFiniteError, "RUNNING step produces valid targets");

    // In term-major with backfill=true, first 15 floats are 5 copies of base_ang_vel * 0.2 = [0.2, 0.4, -0.6]
    for (int t = 0; t < 5; ++t)
    {
        CHECK_NEAR(capturedObs[t * 3 + 0], 0.2, 1e-5, "term-major ang_vel x backfill");
        CHECK_NEAR(capturedObs[t * 3 + 1], 0.4, 1e-5, "term-major ang_vel y backfill");
        CHECK_NEAR(capturedObs[t * 3 + 2], -0.6, 1e-5, "term-major ang_vel z backfill");
    }
    // Check policy_to_rbt_map: policy[1] (r_hip_pitch, raw=0.2, scaled=0.05) -> rbt[6]
    CHECK_NEAR(runRes.targetRbtPos[6], 0.2 * 0.25, 1e-6, "policy_to_rbt_map[1] -> rbt[6]");
    // policy[0] (l_hip_pitch, raw=0.1, scaled=0.025) -> rbt[0]
    CHECK_NEAR(runRes.targetRbtPos[0], 0.1 * 0.25, 1e-6, "policy_to_rbt_map[0] -> rbt[0]");

    // 4. Verify C ABI smoke test
    ht_policy_handle_t h = ht_policy_create(cfgPath.c_str());
    CHECK(h != nullptr, "C ABI create");
    CHECK(ht_policy_num_actions(h) == 12, "C ABI num_actions");
    CHECK(ht_policy_obs_dim(h) == 235, "C ABI obs_dim");
    double tau[12] = {0.0};
    double q0[12] = {0.0};
    double dq0[12] = {0.0};
    double tgt[12] = {0.1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    ht_policy_compute_pd(h, q0, dq0, tgt, 12, 1.0, 0, 21.0, tau);
    CHECK_NEAR(tau[0], 50.0 * 0.1, 1e-6, "C ABI PD torque kp[0] * 0.1");
    ht_policy_destroy(h);

    std::printf("ALL PolicyCore C++ & C ABI tests PASSED!\n");
    return 0;
}
