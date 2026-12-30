"""Python ctypes binding for the ROS-independent C++ PolicyCore shared library."""

import ctypes
from pathlib import Path
import numpy as np

HT_INFER_CALLBACK = ctypes.CFUNCTYPE(
    ctypes.c_int,
    ctypes.POINTER(ctypes.c_float),
    ctypes.c_int,
    ctypes.POINTER(ctypes.c_float),
    ctypes.c_int,
    ctypes.c_void_p,
)


def _load_library(lib_path=None):
    candidates = []
    if lib_path is not None:
        candidates.append(Path(lib_path))
    here = Path(__file__).resolve().parent
    candidates.extend(
        [
            here / "build" / "libhightorque_policy_core.so",
            here / "build" / "Release" / "libhightorque_policy_core.so",
        ]
    )
    for path in candidates:
        if path.is_file():
            return ctypes.CDLL(str(path)), path
    raise FileNotFoundError(
        "libhightorque_policy_core.so not found. Build it first via: bash apps/simulation/build.sh"
    )


class PolicyCoreBinding:
    """Thin ctypes wrapper around the exact C++ PolicyCore used by the real robot."""

    STATE_NOT_READY = 0
    STATE_RESETTING = 1
    STATE_STANDBY = 2
    STATE_RUNNING = 3

    def __init__(self, config_yaml_path, lib_path=None):
        self._lib, self.lib_path = _load_library(lib_path)
        self._bind_signatures()

        self._handle = self._lib.ht_policy_create(str(config_yaml_path).encode("utf-8"))
        if not self._handle:
            raise RuntimeError(f"Failed to create PolicyCore from {config_yaml_path}")

        self.num_actions = int(self._lib.ht_policy_num_actions(self._handle))
        self.obs_dim = int(self._lib.ht_policy_obs_dim(self._handle))
        self.dt = float(self._lib.ht_policy_dt(self._handle))
        self.decimation = int(self._lib.ht_policy_decimation(self._handle))
        self.rl_freq = float(self._lib.ht_policy_rl_freq(self._handle))
        self.pd_freq = float(self._lib.ht_policy_pd_freq(self._handle))
        self.protect_kd = float(self._lib.ht_policy_protect_kd(self._handle))
        self.policy_name = self._lib.ht_policy_name(self._handle).decode("utf-8")
        self.joint_names = tuple(
            self._lib.ht_policy_joint_name(self._handle, i).decode("utf-8")
            for i in range(self.num_actions)
        )

        kp = (ctypes.c_double * self.num_actions)()
        kd = (ctypes.c_double * self.num_actions)()
        self._lib.ht_policy_get_pd_gains(self._handle, kp, kd, self.num_actions)
        self.kp = np.array(kp[:], dtype=np.float64)
        self.kd = np.array(kd[:], dtype=np.float64)

        default_pos = (ctypes.c_double * self.num_actions)()
        self._lib.ht_policy_get_default_dof_pos(self._handle, default_pos, self.num_actions)
        self.default_dof_pos = np.array(default_pos[:], dtype=np.float64)

        cmd_lim = (ctypes.c_double * 6)()
        self._lib.ht_policy_get_cmd_limits(self._handle, cmd_lim)
        self.cmd_limits = tuple(float(v) for v in cmd_lim[:])

        self._q_buf = (ctypes.c_double * self.num_actions)()
        self._dq_buf = (ctypes.c_double * self.num_actions)()
        self._tgt_buf = (ctypes.c_double * self.num_actions)()
        self._tau_buf = (ctypes.c_double * self.num_actions)()

    def _bind_signatures(self):
        lib = self._lib
        c_void_p = ctypes.c_void_p
        c_int = ctypes.c_int
        c_double = ctypes.c_double
        c_char_p = ctypes.c_char_p
        p_double = ctypes.POINTER(c_double)
        p_float = ctypes.POINTER(ctypes.c_float)
        p_int = ctypes.POINTER(c_int)

        lib.ht_policy_create.argtypes = [c_char_p]
        lib.ht_policy_create.restype = c_void_p
        lib.ht_policy_destroy.argtypes = [c_void_p]
        lib.ht_policy_destroy.restype = None

        lib.ht_policy_num_actions.argtypes = [c_void_p]
        lib.ht_policy_num_actions.restype = c_int
        lib.ht_policy_obs_dim.argtypes = [c_void_p]
        lib.ht_policy_obs_dim.restype = c_int
        lib.ht_policy_dt.argtypes = [c_void_p]
        lib.ht_policy_dt.restype = c_double
        lib.ht_policy_decimation.argtypes = [c_void_p]
        lib.ht_policy_decimation.restype = c_int
        lib.ht_policy_rl_freq.argtypes = [c_void_p]
        lib.ht_policy_rl_freq.restype = c_double
        lib.ht_policy_pd_freq.argtypes = [c_void_p]
        lib.ht_policy_pd_freq.restype = c_double
        lib.ht_policy_protect_kd.argtypes = [c_void_p]
        lib.ht_policy_protect_kd.restype = c_double
        lib.ht_policy_name.argtypes = [c_void_p]
        lib.ht_policy_name.restype = c_char_p
        lib.ht_policy_joint_name.argtypes = [c_void_p, c_int]
        lib.ht_policy_joint_name.restype = c_char_p
        lib.ht_policy_get_pd_gains.argtypes = [c_void_p, p_double, p_double, c_int]
        lib.ht_policy_get_pd_gains.restype = c_int
        lib.ht_policy_get_default_dof_pos.argtypes = [c_void_p, p_double, c_int]
        lib.ht_policy_get_default_dof_pos.restype = c_int
        lib.ht_policy_get_cmd_limits.argtypes = [c_void_p, p_double]
        lib.ht_policy_get_cmd_limits.restype = c_int

        lib.ht_policy_set_sensor.argtypes = [
            c_void_p, p_double, p_double, c_int,
            c_double, c_double, c_double, c_double,
            c_double, c_double, c_double,
        ]
        lib.ht_policy_set_sensor.restype = None

        lib.ht_policy_set_command.argtypes = [c_void_p, c_double, c_double, c_double]
        lib.ht_policy_set_command.restype = None
        lib.ht_policy_clear_command.argtypes = [c_void_p]
        lib.ht_policy_clear_command.restype = None

        lib.ht_policy_begin_reset.argtypes = [c_void_p, c_double]
        lib.ht_policy_begin_reset.restype = c_double
        lib.ht_policy_toggle_running.argtypes = [c_void_p]
        lib.ht_policy_toggle_running.restype = c_int
        lib.ht_policy_reset_to_not_ready.argtypes = [c_void_p]
        lib.ht_policy_reset_to_not_ready.restype = None

        lib.ht_policy_state.argtypes = [c_void_p]
        lib.ht_policy_state.restype = c_int
        lib.ht_policy_state_name.argtypes = [c_void_p]
        lib.ht_policy_state_name.restype = c_char_p
        lib.ht_policy_check_tilt.argtypes = [c_void_p, p_double]
        lib.ht_policy_check_tilt.restype = c_int

        lib.ht_policy_step.argtypes = [
            c_void_p, c_double, HT_INFER_CALLBACK, c_void_p,
            p_double, c_int, p_int, p_int, p_int,
        ]
        lib.ht_policy_step.restype = c_int

        lib.ht_policy_compute_pd.argtypes = [
            c_void_p, p_double, p_double, p_double, c_int,
            c_double, c_int, c_double, p_double,
        ]
        lib.ht_policy_compute_pd.restype = None

        lib.ht_policy_get_projected_gravity.argtypes = [c_void_p, p_double]
        lib.ht_policy_get_projected_gravity.restype = c_int
        lib.ht_policy_get_last_obs.argtypes = [c_void_p, p_float, c_int]
        lib.ht_policy_get_last_obs.restype = c_int

    def close(self):
        if getattr(self, "_handle", None):
            self._lib.ht_policy_destroy(self._handle)
            self._handle = None

    def __del__(self):
        self.close()

    def set_sensor(self, q_rbt, dq_rbt, quat_wxyz, ang_vel):
        for i in range(self.num_actions):
            self._q_buf[i] = float(q_rbt[i])
            self._dq_buf[i] = float(dq_rbt[i])
        self._lib.ht_policy_set_sensor(
            self._handle,
            self._q_buf,
            self._dq_buf,
            self.num_actions,
            float(quat_wxyz[0]),
            float(quat_wxyz[1]),
            float(quat_wxyz[2]),
            float(quat_wxyz[3]),
            float(ang_vel[0]),
            float(ang_vel[1]),
            float(ang_vel[2]),
        )

    def set_command(self, vx, vy, dyaw):
        self._lib.ht_policy_set_command(self._handle, float(vx), float(vy), float(dyaw))

    def clear_command(self):
        self._lib.ht_policy_clear_command(self._handle)

    def begin_reset(self, now_sec):
        return float(self._lib.ht_policy_begin_reset(self._handle, float(now_sec)))

    def toggle_running(self):
        return bool(self._lib.ht_policy_toggle_running(self._handle))

    def reset_to_not_ready(self):
        self._lib.ht_policy_reset_to_not_ready(self._handle)

    @property
    def state(self):
        return int(self._lib.ht_policy_state(self._handle))

    @property
    def state_name(self):
        return self._lib.ht_policy_state_name(self._handle).decode("utf-8")

    def check_tilt(self):
        tilt = ctypes.c_double(0.0)
        tripped = bool(self._lib.ht_policy_check_tilt(self._handle, ctypes.byref(tilt)))
        return tripped, float(tilt.value)

    def step(self, now_sec, infer_fn=None):
        """Advance the C++ PolicyCore by one RL control step."""
        c_cb = HT_INFER_CALLBACK(0)
        if infer_fn is not None:
            def _wrapped(obs_ptr, obs_size, out_ptr, act_size, _user_data):
                obs_arr = np.ctypeslib.as_array(obs_ptr, shape=(obs_size,))
                out = infer_fn(obs_arr)
                if out is None or len(out) < act_size:
                    return 0
                for i in range(act_size):
                    out_ptr[i] = float(out[i])
                return 1

            c_cb = HT_INFER_CALLBACK(_wrapped)

        has_target = ctypes.c_int(0)
        reset_completed = ctypes.c_int(0)
        state_val = ctypes.c_int(0)

        rc = self._lib.ht_policy_step(
            self._handle,
            float(now_sec),
            c_cb,
            None,
            self._tgt_buf,
            self.num_actions,
            ctypes.byref(has_target),
            ctypes.byref(reset_completed),
            ctypes.byref(state_val),
        )
        target = np.array(self._tgt_buf[:], dtype=np.float64) if has_target.value else None
        return {
            "ok": rc == 0,
            "has_target": bool(has_target.value),
            "reset_completed": bool(reset_completed.value),
            "state": int(state_val.value),
            "state_name": self.state_name,
            "target": target,
        }

    def compute_pd(self, q_rbt, dq_rbt, target_rbt, kp_scale=1.0, damping_only=False, effort_limit=21.0):
        for i in range(self.num_actions):
            self._q_buf[i] = float(q_rbt[i])
            self._dq_buf[i] = float(dq_rbt[i])
            self._tgt_buf[i] = float(target_rbt[i]) if target_rbt is not None else 0.0
        self._lib.ht_policy_compute_pd(
            self._handle,
            self._q_buf,
            self._dq_buf,
            self._tgt_buf,
            self.num_actions,
            float(kp_scale),
            1 if damping_only else 0,
            float(effort_limit),
            self._tau_buf,
        )
        return np.array(self._tau_buf[:], dtype=np.float64)
