// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

// Joint arrays are in ZJT controller order: [RIGHT 0..5, LEFT 0..5].
// mode is zjt_pi::HLQRobotState (wait=1, reset=2, stand=3, walk=4, sin=6, ik=7).
// desired15: [vx, vy, wz, x, y, z, roll, pitch, yaw, rx, ry, rz, lx, ly, lz].

void* zjt_model_create(double control_period_sec, const char* urdf_path);
void zjt_model_destroy(void* handle);

int zjt_model_mit(void* handle, double* kp, double* kd, double* ff);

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
                   double* target_tau12);

#ifdef __cplusplus
}
#endif
