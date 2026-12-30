// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#include "model_control_c_api.h"

#include "api/zjt_pi_runtime.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <string>

namespace
{
constexpr int kN = 12;
}

extern "C"
{

void* zjt_model_create(double control_period_sec, const char* urdf_path)
{
    if (control_period_sec <= 0.0) control_period_sec = 0.004;
    const std::string urdf = urdf_path ? std::string(urdf_path) : std::string();
    auto* rt = new zjt_pi::ZjtPiRuntime(control_period_sec, urdf);
    rt->setRecordCsv(false);
    return rt;
}

void zjt_model_destroy(void* handle)
{
    delete static_cast<zjt_pi::ZjtPiRuntime*>(handle);
}

int zjt_model_mit(void* handle, double* kp, double* kd, double* ff)
{
    if (!handle || !kp || !kd || !ff) return -1;
    const auto& cmd = static_cast<zjt_pi::ZjtPiRuntime*>(handle)->mit();
    std::copy_n(cmd.kp.data(), kN, kp);
    std::copy_n(cmd.kd.data(), kN, kd);
    std::copy_n(cmd.feedforward.data(), kN, ff);
    return 0;
}

int zjt_model_step(void* handle,
                   const double* q12,
                   const double* dq12,
                   const double* tau12,
                   double roll, double pitch, double yaw,
                   double wx, double wy, double wz,
                   double ax, double ay, double az,
                   int mode,
                   const double* desired15,
                   double* target_q12,
                   double* target_dq12,
                   double* target_tau12)
{
    if (!handle || !q12 || !dq12 || !tau12 || !desired15 ||
        !target_q12 || !target_dq12 || !target_tau12)
    {
        return -1;
    }

    std::array<double, kN> q{}, dq{}, tau{};
    std::memcpy(q.data(), q12, sizeof(q));
    std::memcpy(dq.data(), dq12, sizeof(dq));
    std::memcpy(tau.data(), tau12, sizeof(tau));

    zjt_pi::UserInterface desired{};
    desired.command = mode;
    desired.desired_vx = desired15[0];
    desired.desired_vy = desired15[1];
    desired.desired_wz = desired15[2];
    desired.desired_x = desired15[3];
    desired.desired_y = desired15[4];
    desired.desired_z = desired15[5];
    desired.desired_roll = desired15[6];
    desired.desired_pitch = desired15[7];
    desired.desired_yaw = desired15[8];
    desired.desired_rfoot_x = desired15[9];
    desired.desired_rfoot_y = desired15[10];
    desired.desired_rfoot_z = desired15[11];
    desired.desired_lfoot_x = desired15[12];
    desired.desired_lfoot_y = desired15[13];
    desired.desired_lfoot_z = desired15[14];

    auto* runtime = static_cast<zjt_pi::ZjtPiRuntime*>(handle);
    runtime->setSensor(q, dq, tau, roll, pitch, yaw, wx, wy, wz, ax, ay, az);
    runtime->setDesired(desired);
    runtime->step();

    std::memcpy(target_q12, runtime->targetPos().data(), kN * sizeof(double));
    std::memcpy(target_dq12, runtime->targetVel().data(), kN * sizeof(double));
    std::memcpy(target_tau12, runtime->targetTau().data(), kN * sizeof(double));

    const bool ok = std::all_of(runtime->targetTau().begin(), runtime->targetTau().end(),
                                [](double v) { return std::isfinite(v); }) &&
                    std::all_of(runtime->targetPos().begin(), runtime->targetPos().end(),
                                [](double v) { return std::isfinite(v); });
    return ok ? 0 : -2;
}

} // extern "C"
