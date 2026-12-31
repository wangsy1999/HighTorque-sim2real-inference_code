#!/usr/bin/env python3
# Copyright (c) 2026 Siyuan Wang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE
"""MuJoCo Sim2Sim runner backed by compiled C++ BeyondMimicCore (`libhightorque_beyondmimic_core.so`).

Default workflow:
  1. Start standing still at default_joint_pos (`STANDBY`).
  2. Press `d` (in 3D window or terminal) to dance once (frames 0..N-1).
  3. Smoothly return to standing (`default_joint_pos`) when finished.
"""

from __future__ import annotations

import argparse
from collections import deque
import ctypes
import math
import os
from pathlib import Path
import select
import sys
import termios
import threading
import time
import tty

if (
    os.environ.get("DISPLAY")
    and os.environ.get("WAYLAND_DISPLAY")
    and not os.environ.get("SIM2SIM_USE_WAYLAND")
    and "--headless" not in sys.argv
):
    os.environ.pop("WAYLAND_DISPLAY", None)
    os.environ.pop("EGL_PLATFORM", None)
    os.environ["XDG_SESSION_TYPE"] = "x11"

import mujoco
import numpy as np
import onnxruntime as ort

SIM_DIR = Path(__file__).resolve().parent
ROOT_DIR = SIM_DIR.parent.parent
DEFAULT_CONFIG = ROOT_DIR / "apps" / "beyondmimic" / "config" / "pi_plus_beyondmimic.json"
DEFAULT_XML = SIM_DIR / "assets" / "pi_plus" / "pi_plus.xml"
DEFAULT_LIB = SIM_DIR / "build" / "libhightorque_beyondmimic_core.so"

_INFER_CB = ctypes.CFUNCTYPE(
    ctypes.c_int,
    ctypes.POINTER(ctypes.c_float),
    ctypes.c_int,
    ctypes.POINTER(ctypes.c_float),
    ctypes.c_int,
    ctypes.c_void_p,
)


def _mj_joint_name(name: str) -> str:
    return name if name.endswith("_joint") else f"{name}_joint"


def _smoothstep(u: float) -> float:
    u = max(0.0, min(1.0, u))
    return u * u * (3.0 - 2.0 * u)


class NonBlockingTerminal:
    def __init__(self, enabled: bool):
        self.fd = sys.stdin.fileno() if (enabled and sys.stdin.isatty()) else None
        self.old = None
        if self.fd is not None:
            self.old = termios.tcgetattr(self.fd)
            tty.setcbreak(self.fd)

    def read_key(self) -> str | None:
        if self.fd is None:
            return None
        r, _, _ = select.select([self.fd], [], [], 0.0)
        return sys.stdin.read(1) if r else None

    def close(self):
        if self.fd is not None and self.old is not None:
            try:
                termios.tcsetattr(self.fd, termios.TCSADRAIN, self.old)
            except Exception:
                pass
            self.fd = None


class BeyondMimicBinding:
    def __init__(self, config_path: Path, lib_path: Path | None = None):
        self.lib_path = (lib_path or DEFAULT_LIB).resolve()
        if not self.lib_path.is_file():
            raise FileNotFoundError(f"Missing {self.lib_path}; run bash apps/simulation/build.sh")
        self.lib = ctypes.CDLL(str(self.lib_path))
        self.lib.ht_bm_create.argtypes = [ctypes.c_char_p]
        self.lib.ht_bm_create.restype = ctypes.c_void_p
        self.lib.ht_bm_destroy.argtypes = [ctypes.c_void_p]
        self.lib.ht_bm_num_actions.argtypes = [ctypes.c_void_p]
        self.lib.ht_bm_obs_dim.argtypes = [ctypes.c_void_p]
        self.lib.ht_bm_num_frames.argtypes = [ctypes.c_void_p]
        self.lib.ht_bm_rl_freq.argtypes = [ctypes.c_void_p]
        self.lib.ht_bm_rl_freq.restype = ctypes.c_double
        self.lib.ht_bm_pd_freq.argtypes = [ctypes.c_void_p]
        self.lib.ht_bm_pd_freq.restype = ctypes.c_double
        self.lib.ht_bm_policy_path.argtypes = [ctypes.c_void_p]
        self.lib.ht_bm_policy_path.restype = ctypes.c_char_p
        self.lib.ht_bm_joint_name.argtypes = [ctypes.c_void_p, ctypes.c_int]
        self.lib.ht_bm_joint_name.restype = ctypes.c_char_p
        self.lib.ht_bm_get_pd_gains.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.c_int]
        self.lib.ht_bm_get_effort_limits.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_int]
        self.lib.ht_bm_get_default_dof_pos.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_double), ctypes.c_int]
        self.lib.ht_bm_get_motion_frame.argtypes = [
            ctypes.c_void_p, ctypes.c_int,
            ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.c_int,
            ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double),
        ]
        self.lib.ht_bm_set_sensor.argtypes = [
            ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_double), ctypes.c_int,
            ctypes.c_double, ctypes.c_double, ctypes.c_double, ctypes.c_double,
            ctypes.c_double, ctypes.c_double, ctypes.c_double,
        ]
        self.lib.ht_bm_reset_motion.argtypes = [ctypes.c_void_p]
        self.lib.ht_bm_step.argtypes = [
            ctypes.c_void_p, _INFER_CB, ctypes.c_void_p,
            ctypes.POINTER(ctypes.c_double), ctypes.c_int,
            ctypes.POINTER(ctypes.c_int), ctypes.POINTER(ctypes.c_int),
        ]

        self.h = self.lib.ht_bm_create(str(config_path.resolve()).encode("utf-8"))
        if not self.h:
            raise RuntimeError(f"Failed to initialize BeyondMimicCore from {config_path}")

        self.num_actions = int(self.lib.ht_bm_num_actions(self.h))
        self.obs_dim = int(self.lib.ht_bm_obs_dim(self.h))
        self.num_frames = int(self.lib.ht_bm_num_frames(self.h))
        self.rl_freq = float(self.lib.ht_bm_rl_freq(self.h))
        self.pd_freq = float(self.lib.ht_bm_pd_freq(self.h))
        self.policy_path = Path(self.lib.ht_bm_policy_path(self.h).decode("utf-8"))
        self.joint_names = [self.lib.ht_bm_joint_name(self.h, i).decode("utf-8") for i in range(self.num_actions)]

        kp = (ctypes.c_double * self.num_actions)()
        kd = (ctypes.c_double * self.num_actions)()
        eff = (ctypes.c_double * self.num_actions)()
        qdef = (ctypes.c_double * self.num_actions)()
        self.lib.ht_bm_get_pd_gains(self.h, kp, kd, self.num_actions)
        self.lib.ht_bm_get_effort_limits(self.h, eff, self.num_actions)
        self.lib.ht_bm_get_default_dof_pos(self.h, qdef, self.num_actions)
        self.kp = np.ctypeslib.as_array(kp).copy()
        self.kd = np.ctypeslib.as_array(kd).copy()
        self.effort = np.ctypeslib.as_array(eff).copy()
        self.default_dof_pos = np.ctypeslib.as_array(qdef).copy()

    def close(self):
        if getattr(self, "h", None):
            self.lib.ht_bm_destroy(self.h)
            self.h = None

    def reset_motion(self):
        self.lib.ht_bm_reset_motion(self.h)

    def motion_frame(self, idx: int):
        q = (ctypes.c_double * self.num_actions)()
        dq = (ctypes.c_double * self.num_actions)()
        pos = (ctypes.c_double * 3)()
        quat = (ctypes.c_double * 4)()
        self.lib.ht_bm_get_motion_frame(self.h, idx, q, dq, self.num_actions, pos, quat)
        return (
            np.ctypeslib.as_array(q).copy(),
            np.ctypeslib.as_array(dq).copy(),
            np.ctypeslib.as_array(pos).copy(),
            np.ctypeslib.as_array(quat).copy(),
        )

    def set_sensor(self, q: np.ndarray, dq: np.ndarray, quat_wxyz: np.ndarray, gyro: np.ndarray):
        qc = np.ascontiguousarray(q, dtype=np.float64)
        dqc = np.ascontiguousarray(dq, dtype=np.float64)
        self.lib.ht_bm_set_sensor(
            self.h,
            qc.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            dqc.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            self.num_actions,
            float(quat_wxyz[0]), float(quat_wxyz[1]), float(quat_wxyz[2]), float(quat_wxyz[3]),
            float(gyro[0]), float(gyro[1]), float(gyro[2]),
        )

    def step(self, infer_fn):
        tgt = (ctypes.c_double * self.num_actions)()
        fi = ctypes.c_int(0)
        done = ctypes.c_int(0)

        def _cb(obs_ptr, obs_len, out_ptr, out_len, _user):
            obs = np.ctypeslib.as_array(obs_ptr, shape=(obs_len,)).copy()
            act = infer_fn(obs)
            if act.shape[0] != out_len:
                return 0
            for i in range(out_len):
                out_ptr[i] = float(act[i])
            return 1

        rc = self.lib.ht_bm_step(self.h, _INFER_CB(_cb), None, tgt, self.num_actions, ctypes.byref(fi), ctypes.byref(done))
        if rc != 0:
            raise RuntimeError(f"ht_bm_step failed (rc={rc})")
        return np.ctypeslib.as_array(tgt).copy(), int(fi.value), bool(done.value)


def tilt_deg_from_quat_wxyz(q: np.ndarray) -> float:
    w, x, y, z = q / max(np.linalg.norm(q), 1e-12)
    gz = -(1.0 - 2.0 * (x * x + y * y))
    return math.degrees(math.acos(max(-1.0, min(1.0, -gz))))


def main():
    parser = argparse.ArgumentParser(description="Pi Plus BeyondMimic MuJoCo Sim2Sim (Stand -> D=Dance -> Return to Stand)")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--onnx", type=Path, default=None)
    parser.add_argument("--lib", type=Path, default=None)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--auto-dance", action="store_true", help="Automatically trigger dance after standing")
    parser.add_argument("--stand-seconds", type=float, default=1.0, help="Pre-dance stand time with --auto-dance")
    parser.add_argument("--return-seconds", type=float, default=1.5, help="Smooth return-to-stand blend duration")
    parser.add_argument("--duration", type=float, default=0.0, help="Stop after N sim seconds (0=infinite interactive or auto-done)")
    parser.add_argument("--effort-source", choices=("xml", "env"), default="env")
    args = parser.parse_args()

    core = BeyondMimicBinding(args.config, lib_path=args.lib)
    onnx_path = (args.onnx or core.policy_path).resolve()
    sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    in_name = sess.get_inputs()[0].name
    if sess.get_inputs()[0].shape[-1] != core.obs_dim:
        raise ValueError(f"ONNX obs dim mismatch vs BeyondMimicCore ({core.obs_dim})")

    def infer_fn(obs: np.ndarray) -> np.ndarray:
        return np.asarray(sess.run(None, {in_name: obs.reshape(1, -1).astype(np.float32, copy=False)})[0], dtype=np.float32).reshape(-1)

    model = mujoco.MjModel.from_xml_path(str(args.xml.resolve()))
    model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    model.opt.timestep = 0.002
    mj_joints = [_mj_joint_name(n) for n in core.joint_names]
    qpos_adr = np.array([model.jnt_qposadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in mj_joints])
    dof_adr = np.array([model.jnt_dofadr[mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in mj_joints])
    act_ids = np.array([mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_ACTUATOR, n) for n in mj_joints])
    if args.effort_source == "env":
        for i, aid in enumerate(act_ids):
            model.actuator_ctrlrange[aid] = [-core.effort[i], core.effort[i]]

    data = mujoco.MjData(model)
    mujoco.mj_resetData(model, data)
    data.qpos[0:3] = [0.0, 0.0, 0.351]
    data.qpos[3:7] = [1.0, 0.0, 0.0, 0.0]
    data.qpos[qpos_adr] = core.default_dof_pos
    mujoco.mj_forward(model, data)

    ctrl_dt = 1.0 / core.rl_freq
    substeps = max(1, int(round(ctrl_dt / model.opt.timestep)))
    auto_dance = args.auto_dance or args.headless
    return_dur = max(0.2, float(args.return_seconds))

    print("=== Pi Plus BeyondMimic Sim2Sim (Stand -> D=Dance -> Return to Stand) ===", flush=True)
    print(f"  Core   : {core.lib_path}", flush=True)
    print(f"  ONNX   : {onnx_path} (obs={core.obs_dim}, actions={core.num_actions})", flush=True)
    print(f"  Motion : {core.num_frames} frames @ {core.rl_freq:.0f} Hz", flush=True)
    if not args.headless:
        print("  Keys   : D=start/stop dance | P=return to stand | Space/Esc=quit", flush=True)

    pending = deque()
    lock = threading.Lock()

    def on_key(keycode: int):
        if keycode in (ord("d"), ord("D")):
            with lock:
                pending.append("D")
        elif keycode in (ord("p"), ord("P")):
            with lock:
                pending.append("P")
        elif keycode in (32, 256):
            with lock:
                pending.append("Q")

    term = NonBlockingTerminal(enabled=not args.headless)
    viewer_ctx = None
    viewer = None
    if not args.headless:
        from mujoco import viewer as mj_viewer

        viewer_ctx = mj_viewer.launch_passive(model, data, key_callback=on_key, show_left_ui=False, show_right_ui=False)
        viewer = viewer_ctx.__enter__()
        viewer.cam.distance = 1.6
        viewer.cam.elevation = -15.0
        viewer.cam.azimuth = 135.0

    state = "STANDBY"
    target_q = core.default_dof_pos.copy()
    return_start_q = target_q.copy()
    return_t0 = 0.0
    dances_done = 0
    dance_triggered = False
    jpos_errs = []
    max_tilt, max_tau, min_z = 0.0, 0.0, math.inf
    t_wall0 = time.monotonic()
    step = 0
    quit_req = False

    def start_return(sim_t_now: float, q_now: np.ndarray, reason: str):
        nonlocal state, return_start_q, return_t0
        core.reset_motion()
        return_start_q = q_now.copy()
        return_t0 = sim_t_now
        state = "RETURNING"
        print(f"[state] Returning to stand ({reason}, {return_dur:.2f}s) at t={sim_t_now:.2f}s", flush=True)

    try:
        while not quit_req:
            if viewer is not None and not viewer.is_running():
                break
            sim_t = step * ctrl_dt
            if args.duration > 0 and sim_t >= args.duration:
                break

            # Gather keyboard events from terminal and 3D viewer
            tk = term.read_key()
            if tk in ("d", "D"):
                with lock:
                    pending.append("D")
            elif tk in ("p", "P"):
                with lock:
                    pending.append("P")
            elif tk in (" ", "\x1b"):
                with lock:
                    pending.append("Q")

            r_q = data.qpos[qpos_adr].copy()
            r_dq = data.qvel[dof_adr].copy()
            r_quat = data.sensor("orientation").data.copy()
            r_gyro = data.sensor("angular-velocity").data.copy()
            r_pos = data.body("base_link").xpos.copy()

            while True:
                with lock:
                    cmd = pending.popleft() if pending else None
                if cmd is None:
                    break
                if cmd == "Q":
                    quit_req = True
                    break
                elif cmd == "D":
                    if state == "STANDBY":
                        core.reset_motion()
                        state = "DANCING"
                        print(f"[state] DANCING started at t={sim_t:.2f}s", flush=True)
                    elif state == "DANCING":
                        start_return(sim_t, r_q, "stopped by user")
                elif cmd == "P":
                    if state != "STANDBY":
                        start_return(sim_t, r_q, "reset requested")

            if quit_req:
                break

            if auto_dance and not dance_triggered and state == "STANDBY" and sim_t >= args.stand_seconds:
                dance_triggered = True
                core.reset_motion()
                state = "DANCING"
                print(f"[state] DANCING started at t={sim_t:.2f}s", flush=True)

            if state == "STANDBY":
                target_q = core.default_dof_pos.copy()
            elif state == "RETURNING":
                u = (sim_t - return_t0) / return_dur
                s = _smoothstep(u)
                target_q = (1.0 - s) * return_start_q + s * core.default_dof_pos
                if u >= 1.0:
                    target_q = core.default_dof_pos.copy()
                    state = "STANDBY"
                    print(f"[state] STANDBY (back to standing) at t={sim_t:.2f}s", flush=True)
                    if args.headless and args.duration <= 0 and dances_done >= 1:
                        break
            elif state == "DANCING":
                core.set_sensor(r_q, r_dq, r_quat, r_gyro)
                target_q, fi, done = core.step(infer_fn)
                m_q, _, _, _ = core.motion_frame(fi)
                jpos_errs.append(float(np.mean(np.abs(r_q - m_q))))
                if done:
                    dances_done += 1
                    start_return(sim_t, r_q, "dance finished")

            tilt = tilt_deg_from_quat_wxyz(r_quat)
            max_tilt = max(max_tilt, tilt)
            min_z = min(min_z, float(r_pos[2]))

            for _ in range(substeps):
                tau = core.kp * (target_q - data.qpos[qpos_adr]) - core.kd * data.qvel[dof_adr]
                if args.effort_source == "env":
                    tau = np.clip(tau, -core.effort, core.effort)
                else:
                    tau = np.clip(tau, model.actuator_ctrlrange[act_ids, 0], model.actuator_ctrlrange[act_ids, 1])
                max_tau = max(max_tau, float(np.max(np.abs(tau))))
                data.ctrl[act_ids] = tau
                mujoco.mj_step(model, data)

            step += 1
            if viewer is not None:
                viewer.cam.lookat[:] = [r_pos[0], r_pos[1], 0.32]
                viewer.sync()
                rem = (t_wall0 + step * ctrl_dt) - time.monotonic()
                if rem > 0:
                    time.sleep(rem)
    finally:
        term.close()
        if viewer_ctx is not None:
            viewer_ctx.__exit__(None, None, None)
        core.close()

    err_str = f"{np.mean(jpos_errs):.4f} rad" if jpos_errs else "N/A"
    print("=== BeyondMimic Summary ===", flush=True)
    print(f"  final_state={state} | dances={dances_done} | sim_time={step * ctrl_dt:.2f}s", flush=True)
    print(f"  mean_|q-q_ref|={err_str} | min_base_z={min_z:.3f} m | max_tilt={max_tilt:.1f} deg | max_|tau|={max_tau:.2f} Nm", flush=True)


if __name__ == "__main__":
    main()
