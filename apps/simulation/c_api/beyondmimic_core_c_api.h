// Copyright (c) 2026 Siyuan Wang
// SPDX-License-Identifier: LicenseRef-MITNC-1.1
// Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef void* ht_bm_handle_t;
typedef int (*ht_bm_infer_callback_t)(const float* obs, int obs_size, float* raw_action_out, int action_size, void* user_data);

ht_bm_handle_t ht_bm_create(const char* config_path);
void ht_bm_destroy(ht_bm_handle_t handle);

int ht_bm_num_actions(ht_bm_handle_t handle);
int ht_bm_obs_dim(ht_bm_handle_t handle);
int ht_bm_num_frames(ht_bm_handle_t handle);
double ht_bm_rl_freq(ht_bm_handle_t handle);
double ht_bm_pd_freq(ht_bm_handle_t handle);
double ht_bm_protect_kd(ht_bm_handle_t handle);
const char* ht_bm_policy_path(ht_bm_handle_t handle);
const char* ht_bm_joint_name(ht_bm_handle_t handle, int idx);

int ht_bm_get_pd_gains(ht_bm_handle_t handle, double* kp_out, double* kd_out, int max_count);
int ht_bm_get_effort_limits(ht_bm_handle_t handle, double* out, int max_count);
int ht_bm_get_default_dof_pos(ht_bm_handle_t handle, double* out, int max_count);
int ht_bm_get_motion_frame(ht_bm_handle_t handle, int frame_idx,
                           double* q_out, double* dq_out, int max_joints,
                           double* anchor_pos3_out, double* anchor_quat_wxyz4_out);

void ht_bm_set_sensor(ht_bm_handle_t handle,
                      const double* q, const double* dq, int count,
                      double qw, double qx, double qy, double qz,
                      double wx, double wy, double wz);
void ht_bm_reset_motion(ht_bm_handle_t handle);
int ht_bm_check_tilt(ht_bm_handle_t handle, double* tilt_rad_out);

int ht_bm_step(ht_bm_handle_t handle,
               ht_bm_infer_callback_t infer_cb, void* user_data,
               double* target_out, int max_count,
               int* frame_idx_out, int* motion_done_out);

#ifdef __cplusplus
}
#endif
