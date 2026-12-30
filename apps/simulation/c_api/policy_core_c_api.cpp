#include "policy_core_c_api.h"
#include "pi_common/reset_trajectory.h"
#include "pi_locomotion_policy.h"

#include <algorithm>
#include <cstring>
#include <string>
#include <vector>

namespace
{

struct PolicyHandleImpl
{
    explicit PolicyHandleImpl(const pi_locomotion::PolicyConfig& cfg)
        : core(cfg), standingPose(core.standingPose()), lastQ(static_cast<size_t>(cfg.numActions), 0.0)
    {
        resetTraj.configure(cfg.numActions, cfg.resetDuration);
    }

    pi_locomotion::PolicyCore core;
    pi_common::JointResetTrajectory resetTraj;
    pi_locomotion::PolicyState state{pi_locomotion::PolicyState::NOT_READY};
    std::vector<double> standingPose;
    std::vector<double> lastQ;
};

inline PolicyHandleImpl* asImpl(ht_policy_handle_t handle) { return static_cast<PolicyHandleImpl*>(handle); }

} // namespace

extern "C" {

ht_policy_handle_t ht_policy_create(const char* config_path)
{
    if (!config_path || config_path[0] == '\0') return nullptr;
    try
    {
        auto cfg = pi_locomotion::PolicyConfig::loadFromFile(config_path);
        return static_cast<ht_policy_handle_t>(new PolicyHandleImpl(cfg));
    }
    catch (...)
    {
        return nullptr;
    }
}

void ht_policy_destroy(ht_policy_handle_t handle) { delete asImpl(handle); }

int ht_policy_num_actions(ht_policy_handle_t h)  { auto* p = asImpl(h); return p ? p->core.config().numActions : 0; }
int ht_policy_obs_dim(ht_policy_handle_t h)      { auto* p = asImpl(h); return p ? p->core.config().totalObsDim() : 0; }
double ht_policy_dt(ht_policy_handle_t h)        { auto* p = asImpl(h); return p ? p->core.config().dt : 0.0; }
int ht_policy_decimation(ht_policy_handle_t h)   { auto* p = asImpl(h); return p ? p->core.config().decimation : 0; }
double ht_policy_rl_freq(ht_policy_handle_t h)   { auto* p = asImpl(h); return p ? p->core.config().rlCtrlFreq : 0.0; }
double ht_policy_pd_freq(ht_policy_handle_t h)   { auto* p = asImpl(h); return p ? p->core.config().pdCtrlFreq : 0.0; }
double ht_policy_protect_kd(ht_policy_handle_t h){ auto* p = asImpl(h); return p ? p->core.config().protectKd : 0.0; }
const char* ht_policy_name(ht_policy_handle_t h) { auto* p = asImpl(h); return p ? p->core.config().policyPath.c_str() : ""; }

const char* ht_policy_joint_name(ht_policy_handle_t h, int idx)
{
    auto* p = asImpl(h);
    if (!p || idx < 0 || idx >= static_cast<int>(p->core.config().jointNames.size())) return "";
    return p->core.config().jointNames[static_cast<size_t>(idx)].c_str();
}

int ht_policy_get_pd_gains(ht_policy_handle_t h, double* kp_out, double* kd_out, int max_count)
{
    auto* p = asImpl(h);
    if (!p || max_count <= 0) return 0;
    const auto& cfg = p->core.config();
    const int n = std::min(max_count, cfg.numActions);
    for (int i = 0; i < n; ++i)
    {
        if (kp_out) kp_out[i] = cfg.kp[static_cast<size_t>(i)];
        if (kd_out) kd_out[i] = cfg.kd[static_cast<size_t>(i)];
    }
    return n;
}

int ht_policy_get_default_dof_pos(ht_policy_handle_t h, double* out, int max_count)
{
    auto* p = asImpl(h);
    if (!p || !out || max_count <= 0) return 0;
    const int n = std::min(max_count, static_cast<int>(p->standingPose.size()));
    for (int i = 0; i < n; ++i) out[i] = p->standingPose[static_cast<size_t>(i)];
    return n;
}

int ht_policy_get_cmd_limits(ht_policy_handle_t h, double* out6)
{
    auto* p = asImpl(h);
    if (!p || !out6) return 0;
    const auto& c = p->core.config();
    out6[0] = c.cmdVelXMin; out6[1] = c.cmdVelXMax;
    out6[2] = c.cmdVelYMin; out6[3] = c.cmdVelYMax;
    out6[4] = c.cmdVelYawMin; out6[5] = c.cmdVelYawMax;
    return 6;
}

void ht_policy_set_sensor(ht_policy_handle_t h, const double* q, const double* dq, int count,
                          double qw, double qx, double qy, double qz, double wx, double wy, double wz)
{
    auto* p = asImpl(h);
    if (!p) return;
    if (q && dq && count > 0)
    {
        const int n = std::min(count, static_cast<int>(p->lastQ.size()));
        for (int i = 0; i < n; ++i) p->lastQ[static_cast<size_t>(i)] = q[i];
        p->core.updateJointState(q, dq, count);
    }
    p->core.updateImu(qw, qx, qy, qz, wx, wy, wz);
}

void ht_policy_set_command(ht_policy_handle_t h, double vx, double vy, double dyaw)
{
    if (auto* p = asImpl(h)) p->core.setCommand(vx, vy, dyaw);
}

void ht_policy_clear_command(ht_policy_handle_t h)
{
    if (auto* p = asImpl(h)) p->core.clearCommand();
}

double ht_policy_begin_reset(ht_policy_handle_t h, double now_sec)
{
    auto* p = asImpl(h);
    if (!p) return 0.0;
    p->core.clearCommand();
    p->core.resetHistory();
    const auto plan = p->resetTraj.start(now_sec, p->lastQ, p->standingPose,
                                         p->core.config().resetDuration, p->core.config().maxResetSpeed);
    p->state = pi_locomotion::PolicyState::RESETTING;
    return plan.durationSec;
}

int ht_policy_toggle_running(ht_policy_handle_t h)
{
    auto* p = asImpl(h);
    if (!p) return 0;
    if (p->state == pi_locomotion::PolicyState::STANDBY)
    {
        p->core.resetHistory();
        p->state = pi_locomotion::PolicyState::RUNNING;
        return 1;
    }
    if (p->state == pi_locomotion::PolicyState::RUNNING)
    {
        p->state = pi_locomotion::PolicyState::STANDBY;
        return 1;
    }
    return 0;
}

void ht_policy_reset_to_not_ready(ht_policy_handle_t h)
{
    if (auto* p = asImpl(h))
    {
        p->state = pi_locomotion::PolicyState::NOT_READY;
        p->core.clearCommand();
        p->core.resetHistory();
    }
}

int ht_policy_state(ht_policy_handle_t h)
{
    auto* p = asImpl(h);
    return p ? static_cast<int>(p->state) : 0;
}

const char* ht_policy_state_name(ht_policy_handle_t h)
{
    auto* p = asImpl(h);
    return p ? pi_locomotion::policyStateToString(p->state) : "INVALID";
}

int ht_policy_check_tilt(ht_policy_handle_t h, double* tilt_rad_out)
{
    auto* p = asImpl(h);
    return (p && p->core.isTiltTripped(tilt_rad_out)) ? 1 : 0;
}

int ht_policy_step(ht_policy_handle_t h, double now_sec, ht_infer_callback_t infer_cb, void* user_data,
                   double* target_out, int max_count, int* has_target_out, int* reset_done_out, int* state_out)
{
    auto* p = asImpl(h);
    if (!p) return -1;

    int hasTarget = 0, resetDone = 0, rc = 0;
    std::vector<double> target;

    if (p->state == pi_locomotion::PolicyState::RESETTING)
    {
        const auto ev = p->resetTraj.evaluate(now_sec);
        if (ev.nonFiniteError)
        {
            rc = -2;
        }
        else
        {
            target = ev.targetPos;
            hasTarget = 1;
            if (ev.completed)
            {
                p->core.resetHistory();
                p->state = pi_locomotion::PolicyState::STANDBY;
                resetDone = 1;
            }
        }
    }
    else if (p->state == pi_locomotion::PolicyState::STANDBY || p->state == pi_locomotion::PolicyState::RUNNING)
    {
        pi_locomotion::PolicyCore::InferCallback cb;
        if (infer_cb)
        {
            cb = [infer_cb, user_data](const float* obs, int os, float* out, int as) {
                return infer_cb(obs, os, out, as, user_data) != 0;
            };
        }
        const auto out = p->core.step(cb, p->state == pi_locomotion::PolicyState::STANDBY);
        if (!out.ok) rc = -2;
        else { target = out.targetRbtPos; hasTarget = 1; }
    }

    if (has_target_out) *has_target_out = hasTarget;
    if (reset_done_out) *reset_done_out = resetDone;
    if (state_out)      *state_out = static_cast<int>(p->state);
    if (hasTarget && target_out && max_count > 0)
    {
        const int n = std::min(max_count, static_cast<int>(target.size()));
        for (int i = 0; i < n; ++i) target_out[i] = target[static_cast<size_t>(i)];
    }
    return rc;
}

void ht_policy_compute_pd(ht_policy_handle_t h, const double* q, const double* dq, const double* tgt,
                          int count, double kp_scale, int damping_only, double effort_limit, double* tau_out)
{
    auto* p = asImpl(h);
    if (!p || !q || !dq || !tgt || !tau_out || count <= 0) return;
    p->core.computePdTorques(q, dq, tgt, count, kp_scale, damping_only != 0, effort_limit, tau_out);
}

int ht_policy_get_projected_gravity(ht_policy_handle_t h, double* g_out3)
{
    auto* p = asImpl(h);
    if (!p || !g_out3) return 0;
    const auto& g = p->core.projectedGravity();
    g_out3[0] = g[0]; g_out3[1] = g[1]; g_out3[2] = g[2];
    return 1;
}

int ht_policy_get_last_obs(ht_policy_handle_t h, float* obs_out, int max_count)
{
    auto* p = asImpl(h);
    if (!p || !obs_out || max_count <= 0) return 0;
    const auto& obs = p->core.lastObsInput();
    const int n = std::min(max_count, static_cast<int>(obs.size()));
    if (n > 0) std::memcpy(obs_out, obs.data(), static_cast<size_t>(n) * sizeof(float));
    return n;
}

} // extern "C"
