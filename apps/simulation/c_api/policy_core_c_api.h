#pragma once

#ifdef __cplusplus
extern "C" {
#endif

typedef void* ht_policy_handle_t;
typedef int (*ht_infer_callback_t)(const float* obs,
                                   int obs_size,
                                   float* raw_action_out,
                                   int action_size,
                                   void* user_data);

ht_policy_handle_t ht_policy_create(const char* config_path);
void ht_policy_destroy(ht_policy_handle_t handle);

int ht_policy_num_actions(ht_policy_handle_t handle);
int ht_policy_obs_dim(ht_policy_handle_t handle);
double ht_policy_dt(ht_policy_handle_t handle);
int ht_policy_decimation(ht_policy_handle_t handle);
double ht_policy_rl_freq(ht_policy_handle_t handle);
double ht_policy_pd_freq(ht_policy_handle_t handle);
double ht_policy_protect_kd(ht_policy_handle_t handle);
const char* ht_policy_name(ht_policy_handle_t handle);
const char* ht_policy_joint_name(ht_policy_handle_t handle, int idx);

int ht_policy_get_pd_gains(ht_policy_handle_t handle, double* kp_out, double* kd_out, int max_count);
int ht_policy_get_default_dof_pos(ht_policy_handle_t handle, double* default_pos_out, int max_count);
int ht_policy_get_cmd_limits(ht_policy_handle_t handle, double* limits_out6);

void ht_policy_set_sensor(ht_policy_handle_t handle,
                          const double* q_rbt,
                          const double* dq_rbt,
                          int count,
                          double qw, double qx, double qy, double qz,
                          double wx, double wy, double wz);

void ht_policy_set_command(ht_policy_handle_t handle, double vx, double vy, double dyaw);
void ht_policy_clear_command(ht_policy_handle_t handle);

double ht_policy_begin_reset(ht_policy_handle_t handle, double now_sec);
int ht_policy_toggle_running(ht_policy_handle_t handle);
void ht_policy_reset_to_not_ready(ht_policy_handle_t handle);

int ht_policy_state(ht_policy_handle_t handle);
const char* ht_policy_state_name(ht_policy_handle_t handle);
int ht_policy_check_tilt(ht_policy_handle_t handle, double* tilt_rad_out);

int ht_policy_step(ht_policy_handle_t handle,
                   double now_sec,
                   ht_infer_callback_t infer_cb,
                   void* user_data,
                   double* target_rbt_out,
                   int max_count,
                   int* has_target_out,
                   int* reset_completed_out,
                   int* state_out);

void ht_policy_compute_pd(ht_policy_handle_t handle,
                          const double* q_rbt,
                          const double* dq_rbt,
                          const double* target_rbt,
                          int count,
                          double kp_scale,
                          int damping_only,
                          double effort_limit,
                          double* tau_out);

int ht_policy_get_projected_gravity(ht_policy_handle_t handle, double* g_out3);
int ht_policy_get_last_obs(ht_policy_handle_t handle, float* obs_out, int max_count);

#ifdef __cplusplus
}
#endif
