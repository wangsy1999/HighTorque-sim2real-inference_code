#include "hightorque_rl_inference/policy_core_c_api.h"
#include "hightorque_rl_inference/policy_core.h"

#include <algorithm>
#include <cstdio>

using hightorque_rl_inference::PolicyConfig;
using hightorque_rl_inference::PolicyCore;
using hightorque_rl_inference::PolicyStepResult;
using hightorque_rl_inference::policyStateToString;

namespace
{

PolicyCore* asCore(ht_policy_handle_t handle)
{
    return static_cast<PolicyCore*>(handle);
}

} // namespace

extern "C" {

ht_policy_handle_t ht_policy_create(const char* config_yaml_path)
{
    std::string err;
    PolicyConfig cfg;
    if (config_yaml_path && config_yaml_path[0] != '\0')
    {
        cfg = PolicyConfig::loadFromYaml(config_yaml_path, &err);
        if (!err.empty())
        {
            std::fprintf(stderr, "[PolicyCore] YAML parse warning (%s): %s\n", config_yaml_path, err.c_str());
        }
    }
    return new PolicyCore(cfg);
}

void ht_policy_destroy(ht_policy_handle_t handle)
{
    delete asCore(handle);
}

int ht_policy_num_actions(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    return core ? core->config().numActions : 0;
}

int ht_policy_obs_dim(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    return core ? core->config().totalObsDim() : 0;
}

double ht_policy_dt(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    return core ? core->config().dt : 0.005;
}

int ht_policy_decimation(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    return core ? core->config().decimation : 4;
}

double ht_policy_rl_freq(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    return core ? core->config().rlCtrlFreq : 50.0;
}

double ht_policy_pd_freq(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    return core ? core->config().pdCtrlFreq : 500.0;
}

double ht_policy_protect_kd(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    return core ? core->config().protectKd : 1.0;
}

const char* ht_policy_name(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    return core ? core->config().policyName.c_str() : "";
}

const char* ht_policy_joint_name(ht_policy_handle_t handle, int index)
{
    auto* core = asCore(handle);
    if (!core || index < 0 || index >= static_cast<int>(core->config().jointNames.size()))
    {
        return "";
    }
    return core->config().jointNames[static_cast<size_t>(index)].c_str();
}

int ht_policy_get_pd_gains(ht_policy_handle_t handle, double* kp_out, double* kd_out, int max_len)
{
    auto* core = asCore(handle);
    if (!core || max_len <= 0)
    {
        return 0;
    }
    const int n = std::min(max_len, core->config().numActions);
    for (int i = 0; i < n; ++i)
    {
        if (kp_out)
        {
            kp_out[i] = core->config().kp[static_cast<size_t>(i)];
        }
        if (kd_out)
        {
            kd_out[i] = core->config().kd[static_cast<size_t>(i)];
        }
    }
    return n;
}

int ht_policy_get_default_dof_pos(ht_policy_handle_t handle, double* pos_out, int max_len)
{
    auto* core = asCore(handle);
    if (!core || !pos_out || max_len <= 0)
    {
        return 0;
    }
    const int n = std::min(max_len, core->config().numActions);
    for (int i = 0; i < n; ++i)
    {
        pos_out[i] = core->config().defaultDofPos[static_cast<size_t>(i)];
    }
    return n;
}

void ht_policy_set_sensor(ht_policy_handle_t handle,
                          const double* q_rbt,
                          const double* dq_rbt,
                          int n_joints,
                          double qw,
                          double qx,
                          double qy,
                          double qz,
                          double wx,
                          double wy,
                          double wz)
{
    auto* core = asCore(handle);
    if (!core)
    {
        return;
    }
    if (q_rbt && dq_rbt && n_joints > 0)
    {
        core->updateJointState(q_rbt, dq_rbt, n_joints);
    }
    core->updateImu(qw, qx, qy, qz, wx, wy, wz);
}

void ht_policy_set_command(ht_policy_handle_t handle, double vx, double vy, double dyaw)
{
    auto* core = asCore(handle);
    if (core)
    {
        core->setCommand(vx, vy, dyaw);
    }
}

void ht_policy_clear_command(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    if (core)
    {
        core->clearCommand();
    }
}

double ht_policy_begin_reset(ht_policy_handle_t handle, double now_sec)
{
    auto* core = asCore(handle);
    return core ? core->beginReset(now_sec) : 0.0;
}

int ht_policy_toggle_running(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    return (core && core->toggleRunning()) ? 1 : 0;
}

void ht_policy_reset_to_not_ready(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    if (core)
    {
        core->resetToNotReady();
    }
}

int ht_policy_state(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    return core ? static_cast<int>(core->state()) : 0;
}

const char* ht_policy_state_name(ht_policy_handle_t handle)
{
    auto* core = asCore(handle);
    return core ? policyStateToString(core->state()) : "UNKNOWN";
}

int ht_policy_check_tilt(ht_policy_handle_t handle, double* tilt_rad_out)
{
    auto* core = asCore(handle);
    if (!core)
    {
        return 0;
    }
    return core->isTiltTripped(tilt_rad_out) ? 1 : 0;
}

int ht_policy_step(ht_policy_handle_t handle,
                   double now_sec,
                   ht_infer_callback_t infer_cb,
                   void* user_data,
                   double* target_rbt_out,
                   int max_len,
                   int* has_target_out,
                   int* reset_completed_out,
                   int* state_out)
{
    auto* core = asCore(handle);
    if (!core)
    {
        return -1;
    }

    PolicyCore::InferCallback cb;
    if (infer_cb)
    {
        cb = [infer_cb, user_data](const float* obs, int obsSize, float* rawOut, int actSize) {
            return infer_cb(obs, obsSize, rawOut, actSize, user_data) != 0;
        };
    }

    PolicyStepResult res = core->step(now_sec, cb);
    if (has_target_out)
    {
        *has_target_out = res.hasTarget ? 1 : 0;
    }
    if (reset_completed_out)
    {
        *reset_completed_out = res.resetCompleted ? 1 : 0;
    }
    if (state_out)
    {
        *state_out = static_cast<int>(res.state);
    }
    if (target_rbt_out && res.hasTarget)
    {
        const int n = std::min(max_len, static_cast<int>(res.targetRbtPos.size()));
        for (int i = 0; i < n; ++i)
        {
            target_rbt_out[i] = res.targetRbtPos[static_cast<size_t>(i)];
        }
    }
    return res.nonFiniteError ? -1 : 0;
}

void ht_policy_compute_pd(ht_policy_handle_t handle,
                          const double* q_rbt,
                          const double* dq_rbt,
                          const double* target_rbt,
                          int n_joints,
                          double kp_scale,
                          int damping_only,
                          double effort_limit,
                          double* tau_out)
{
    auto* core = asCore(handle);
    if (!core || !q_rbt || !dq_rbt || !tau_out || n_joints <= 0)
    {
        return;
    }
    core->computePdTorques(
        q_rbt, dq_rbt, target_rbt, n_joints, kp_scale, damping_only != 0, effort_limit, tau_out);
}

int ht_policy_get_projected_gravity(ht_policy_handle_t handle, double* out_xyz)
{
    auto* core = asCore(handle);
    if (!core || !out_xyz)
    {
        return 0;
    }
    const auto& g = core->projectedGravity();
    out_xyz[0] = g[0];
    out_xyz[1] = g[1];
    out_xyz[2] = g[2];
    return 1;
}

int ht_policy_get_last_obs(ht_policy_handle_t handle, float* out_obs, int max_len)
{
    auto* core = asCore(handle);
    if (!core || !out_obs || max_len <= 0)
    {
        return 0;
    }
    const auto& obs = core->lastObsInput();
    const int n = std::min(max_len, static_cast<int>(obs.size()));
    for (int i = 0; i < n; ++i)
    {
        out_obs[i] = obs[static_cast<size_t>(i)];
    }
    return n;
}

} // extern "C"
