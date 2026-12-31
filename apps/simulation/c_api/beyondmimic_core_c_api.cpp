// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "beyondmimic_core_c_api.h"
#include "pi_beyondmimic_policy.h"

#include <algorithm>
#include <cstdio>
#include <exception>

namespace
{

struct BmHandleImpl
{
    BmHandleImpl(const pi_beyondmimic::BeyondMimicConfig& cfg, pi_beyondmimic::MotionClip clip)
        : core(cfg, std::move(clip)), standingPose(core.standingPose())
    {
    }

    pi_beyondmimic::BeyondMimicCore core;
    std::vector<double> standingPose;
};

inline BmHandleImpl* asImpl(ht_bm_handle_t handle) { return static_cast<BmHandleImpl*>(handle); }

} // namespace

extern "C" {

ht_bm_handle_t ht_bm_create(const char* config_path)
{
    if (!config_path || config_path[0] == '\0') return nullptr;
    try
    {
        auto cfg = pi_beyondmimic::BeyondMimicConfig::loadFromFile(config_path);
        auto clip = pi_beyondmimic::MotionClip::loadFromFile(cfg.motionPath);
        return static_cast<ht_bm_handle_t>(new BmHandleImpl(cfg, std::move(clip)));
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "[BeyondMimicCore] %s\n", e.what());
        return nullptr;
    }
    catch (...)
    {
        return nullptr;
    }
}

void ht_bm_destroy(ht_bm_handle_t handle) { delete asImpl(handle); }

int ht_bm_num_actions(ht_bm_handle_t h)  { auto* p = asImpl(h); return p ? p->core.config().numActions : 0; }
int ht_bm_obs_dim(ht_bm_handle_t h)      { auto* p = asImpl(h); return p ? p->core.config().totalObsDim() : 0; }
int ht_bm_num_frames(ht_bm_handle_t h)   { auto* p = asImpl(h); return p ? static_cast<int>(p->core.motion().numFrames) : 0; }
double ht_bm_rl_freq(ht_bm_handle_t h)   { auto* p = asImpl(h); return p ? p->core.config().rlCtrlFreq : 0.0; }
double ht_bm_pd_freq(ht_bm_handle_t h)   { auto* p = asImpl(h); return p ? p->core.config().pdCtrlFreq : 0.0; }
double ht_bm_protect_kd(ht_bm_handle_t h){ auto* p = asImpl(h); return p ? p->core.config().protectKd : 0.0; }
const char* ht_bm_policy_path(ht_bm_handle_t h) { auto* p = asImpl(h); return p ? p->core.config().policyPath.c_str() : ""; }

const char* ht_bm_joint_name(ht_bm_handle_t h, int idx)
{
    auto* p = asImpl(h);
    if (!p || idx < 0 || idx >= static_cast<int>(p->core.config().jointNames.size())) return "";
    return p->core.config().jointNames[static_cast<size_t>(idx)].c_str();
}

int ht_bm_get_pd_gains(ht_bm_handle_t h, double* kp_out, double* kd_out, int max_count)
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

int ht_bm_get_effort_limits(ht_bm_handle_t h, double* out, int max_count)
{
    auto* p = asImpl(h);
    if (!p || !out || max_count <= 0) return 0;
    const auto& e = p->core.config().effortLimit;
    const int n = std::min(max_count, static_cast<int>(e.size()));
    for (int i = 0; i < n; ++i) out[i] = e[static_cast<size_t>(i)];
    return n;
}

int ht_bm_get_default_dof_pos(ht_bm_handle_t h, double* out, int max_count)
{
    auto* p = asImpl(h);
    if (!p || !out || max_count <= 0) return 0;
    const int n = std::min(max_count, static_cast<int>(p->standingPose.size()));
    for (int i = 0; i < n; ++i) out[i] = p->standingPose[static_cast<size_t>(i)];
    return n;
}

int ht_bm_get_motion_frame(ht_bm_handle_t h, int frame_idx,
                           double* q_out, double* dq_out, int max_joints,
                           double* anchor_pos3_out, double* anchor_quat_wxyz4_out)
{
    auto* p = asImpl(h);
    if (!p || p->core.motion().empty()) return 0;
    const auto& m = p->core.motion();
    const uint32_t fi = static_cast<uint32_t>(std::clamp(frame_idx, 0, static_cast<int>(m.numFrames) - 1));
    const int n = std::min(max_joints, static_cast<int>(m.numJoints));
    const size_t jOff = static_cast<size_t>(fi) * static_cast<size_t>(m.numJoints);
    for (int i = 0; i < n; ++i)
    {
        if (q_out) q_out[i] = m.jointPos[jOff + static_cast<size_t>(i)];
        if (dq_out) dq_out[i] = m.jointVel[jOff + static_cast<size_t>(i)];
    }
    if (anchor_pos3_out)
    {
        const size_t pOff = static_cast<size_t>(fi) * 3u;
        for (int k = 0; k < 3; ++k) anchor_pos3_out[k] = m.anchorPosW[pOff + static_cast<size_t>(k)];
    }
    if (anchor_quat_wxyz4_out)
    {
        const size_t qOff = static_cast<size_t>(fi) * 4u;
        for (int k = 0; k < 4; ++k) anchor_quat_wxyz4_out[k] = m.anchorQuatWxyz[qOff + static_cast<size_t>(k)];
    }
    return n;
}

void ht_bm_set_sensor(ht_bm_handle_t h,
                      const double* q, const double* dq, int count,
                      double qw, double qx, double qy, double qz,
                      double wx, double wy, double wz)
{
    auto* p = asImpl(h);
    if (!p) return;
    if (q && dq && count > 0) p->core.updateJointState(q, dq, count);
    p->core.updateImu(qw, qx, qy, qz, wx, wy, wz);
}

void ht_bm_reset_motion(ht_bm_handle_t h)
{
    if (auto* p = asImpl(h)) p->core.resetMotion();
}

int ht_bm_check_tilt(ht_bm_handle_t h, double* tilt_rad_out)
{
    auto* p = asImpl(h);
    return (p && p->core.isTiltTripped(tilt_rad_out)) ? 1 : 0;
}

int ht_bm_step(ht_bm_handle_t h,
               ht_bm_infer_callback_t infer_cb, void* user_data,
               double* target_out, int max_count,
               int* frame_idx_out, int* motion_done_out)
{
    auto* p = asImpl(h);
    if (!p) return -1;
    pi_beyondmimic::BeyondMimicCore::InferCallback cb;
    if (infer_cb)
    {
        cb = [infer_cb, user_data](const float* obs, int os, float* out, int as) {
            return infer_cb(obs, os, out, as, user_data) != 0;
        };
    }
    const auto out = p->core.step(cb);
    if (!out.ok) return -2;
    if (frame_idx_out) *frame_idx_out = static_cast<int>(out.frameIndex);
    if (motion_done_out) *motion_done_out = out.motionFinished ? 1 : 0;
    if (target_out && max_count > 0)
    {
        const int n = std::min(max_count, static_cast<int>(out.targetRbtPos.size()));
        for (int i = 0; i < n; ++i) target_out[i] = out.targetRbtPos[static_cast<size_t>(i)];
    }
    return 0;
}

} // extern "C"
