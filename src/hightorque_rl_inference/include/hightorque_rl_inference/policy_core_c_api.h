#ifndef HIGHTORQUE_RL_INFERENCE_POLICY_CORE_C_API_H
#define HIGHTORQUE_RL_INFERENCE_POLICY_CORE_C_API_H

#ifdef __cplusplus
extern "C" {
#endif

typedef void* ht_policy_handle_t;

// 推理回调：输入 obs (长度 obs_size)，写入 raw_action_out (长度 action_size)，返回 1 表示成功，0 表示失败
typedef int (*ht_infer_callback_t)(const float* obs,
                                   int obs_size,
                                   float* raw_action_out,
                                   int action_size,
                                   void* user_data);

ht_policy_handle_t ht_policy_create(const char* config_yaml_path);
void ht_policy_destroy(ht_policy_handle_t handle);

int ht_policy_num_actions(ht_policy_handle_t handle);
int ht_policy_obs_dim(ht_policy_handle_t handle);
double ht_policy_dt(ht_policy_handle_t handle);
int ht_policy_decimation(ht_policy_handle_t handle);
double ht_policy_rl_freq(ht_policy_handle_t handle);
double ht_policy_pd_freq(ht_policy_handle_t handle);
double ht_policy_protect_kd(ht_policy_handle_t handle);
const char* ht_policy_name(ht_policy_handle_t handle);
const char* ht_policy_joint_name(ht_policy_handle_t handle, int index);
int ht_policy_get_pd_gains(ht_policy_handle_t handle, double* kp_out, double* kd_out, int max_len);
int ht_policy_get_default_dof_pos(ht_policy_handle_t handle, double* pos_out, int max_len);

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
                          double wz);

void ht_policy_set_command(ht_policy_handle_t handle, double vx, double vy, double dyaw);
void ht_policy_clear_command(ht_policy_handle_t handle);

double ht_policy_begin_reset(ht_policy_handle_t handle, double now_sec);
int ht_policy_toggle_running(ht_policy_handle_t handle);
void ht_policy_reset_to_not_ready(ht_policy_handle_t handle);

int ht_policy_state(ht_policy_handle_t handle);
const char* ht_policy_state_name(ht_policy_handle_t handle);
int ht_policy_check_tilt(ht_policy_handle_t handle, double* tilt_rad_out);

// 返回值: 0=OK, -1=无效句柄或非有限值错误
int ht_policy_step(ht_policy_handle_t handle,
                   double now_sec,
                   ht_infer_callback_t infer_cb,
                   void* user_data,
                   double* target_rbt_out,
                   int max_len,
                   int* has_target_out,
                   int* reset_completed_out,
                   int* state_out);

void ht_policy_compute_pd(ht_policy_handle_t handle,
                          const double* q_rbt,
                          const double* dq_rbt,
                          const double* target_rbt,
                          int n_joints,
                          double kp_scale,
                          int damping_only,
                          double effort_limit,
                          double* tau_out);

int ht_policy_get_projected_gravity(ht_policy_handle_t handle, double* out_xyz);
int ht_policy_get_last_obs(ht_policy_handle_t handle, float* out_obs, int max_len);

#ifdef __cplusplus
}
#endif

#endif // HIGHTORQUE_RL_INFERENCE_POLICY_CORE_C_API_H
