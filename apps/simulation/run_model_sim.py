#!/usr/bin/env python3
# Copyright (c) 2026 Siyuan Wang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

"""ROS-independent MuJoCo Sim2Sim runner for the non-RL ZJT model controller.

Drives the exact compiled C++ ZjtPiRuntime (FK/QP-IK, StateEstimation,
LIPM/DCM walk + Wrench QP, single-support WBC-QP, sin/IK test) inside MuJoCo.

Examples:
    ./pi model-control sim
    ./pi model-control sim --console
    ./pi model-control sim --monitor
    ./pi model-control sim --headless --auto-mode walk --vx 0.15 --duration 3
"""

import argparse
import ctypes
import json
import math
import os
from pathlib import Path
import queue
import select
import socket
import subprocess
import sys
import termios
import time
import tty

# Preserve native Wayland for Qt before selecting X11 for MuJoCo.
CONSOLE_ENV = os.environ.copy()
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

SIM2SIM_DIR = Path(__file__).resolve().parent
ROOT_DIR = SIM2SIM_DIR.parent.parent
DEFAULT_CONFIG = ROOT_DIR / "apps" / "model_control" / "config" / "pi_model_control.json"
DEFAULT_XML = SIM2SIM_DIR / "assets" / "zjt_pi" / "Pi_S_12L0A0G0H0W_261103.xml"
DEFAULT_LIB = SIM2SIM_DIR / "build" / "libhightorque_model_control_core.so"

# ZJT controller internal joint order: [RIGHT 0..5, LEFT 0..5]
JOINT_NAMES_ZJT = [
    "r_hip_pitch_joint", "r_hip_roll_joint", "r_thigh_joint",
    "r_calf_joint", "r_ankle_pitch_joint", "r_ankle_roll_joint",
    "l_hip_pitch_joint", "l_hip_roll_joint", "l_thigh_joint",
    "l_calf_joint", "l_ankle_pitch_joint", "l_ankle_roll_joint",
]

MODE_WAIT = 1
MODE_RESET = 2
MODE_STAND = 3
MODE_WALK = 4
MODE_SIN = 6
MODE_IK = 7
MODE_MAP = {
    "wait": MODE_WAIT,
    "reset": MODE_RESET,
    "stand": MODE_STAND,
    "walk": MODE_WALK,
    "sin": MODE_SIN,
    "ik": MODE_IK,
}
MODE_NAMES = {v: k.upper() for k, v in MODE_MAP.items()}


def quat_to_rpy(q):
    w, x, y, z = float(q[0]), float(q[1]), float(q[2]), float(q[3])
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = max(-1.0, min(1.0, 2.0 * (w * y - z * x)))
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)
    return roll, pitch, yaw


def zjt_to_rbt(arr12):
    """Convert [R0..5, L0..5] -> [L0..5, R0..5] for monitor compatibility."""
    return np.concatenate([arr12[6:12], arr12[0:6]])


def rbt_to_zjt(arr12):
    """Convert [L0..5, R0..5] -> [R0..5, L0..5]."""
    return np.concatenate([arr12[6:12], arr12[0:6]])


class NonBlockingTerminal:
    def __init__(self, enabled=True):
        self.active = False
        self._fd = None
        self._old = None
        if enabled and sys.stdin.isatty():
            try:
                self._fd = sys.stdin.fileno()
                self._old = termios.tcgetattr(self._fd)
                tty.setcbreak(self._fd)
                self.active = True
            except termios.error:
                self.active = False

    def read_key(self):
        if not self.active:
            return None
        r, _, _ = select.select([sys.stdin], [], [], 0.0)
        if not r:
            return None
        return sys.stdin.read(1)

    def restore(self):
        if self.active and self._old is not None:
            try:
                termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old)
            except termios.error:
                pass
            self.active = False


class ModelControlCore:
    def __init__(self, lib_path: Path, control_period: float, urdf_path: str):
        self._lib = ctypes.CDLL(str(lib_path))
        self._lib.zjt_model_create.argtypes = [ctypes.c_double, ctypes.c_char_p]
        self._lib.zjt_model_create.restype = ctypes.c_void_p
        self._lib.zjt_model_destroy.argtypes = [ctypes.c_void_p]
        self._lib.zjt_model_destroy.restype = None
        p_d = ctypes.POINTER(ctypes.c_double)
        self._lib.zjt_model_mit.argtypes = [ctypes.c_void_p, p_d, p_d, p_d]
        self._lib.zjt_model_mit.restype = ctypes.c_int
        self._lib.zjt_model_step.argtypes = [
            ctypes.c_void_p,
            p_d, p_d, p_d,
            ctypes.c_double, ctypes.c_double, ctypes.c_double,
            ctypes.c_double, ctypes.c_double, ctypes.c_double,
            ctypes.c_double, ctypes.c_double, ctypes.c_double,
            ctypes.c_int, p_d,
            p_d, p_d, p_d,
        ]
        self._lib.zjt_model_step.restype = ctypes.c_int

        self._handle = self._lib.zjt_model_create(control_period, urdf_path.encode("utf-8"))
        if not self._handle:
            raise RuntimeError("zjt_model_create returned null")

    def step(self, q, dq, tau, roll, pitch, yaw, gyro, accel, mode, desired15):
        q_c = np.ascontiguousarray(q, dtype=np.float64)
        dq_c = np.ascontiguousarray(dq, dtype=np.float64)
        tau_c = np.ascontiguousarray(tau, dtype=np.float64)
        des_c = np.ascontiguousarray(desired15, dtype=np.float64)
        tq = np.zeros(12, dtype=np.float64)
        tdq = np.zeros(12, dtype=np.float64)
        ttau = np.zeros(12, dtype=np.float64)
        rc = self._lib.zjt_model_step(
            self._handle,
            q_c.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            dq_c.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            tau_c.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            float(roll), float(pitch), float(yaw),
            float(gyro[0]), float(gyro[1]), float(gyro[2]),
            float(accel[0]), float(accel[1]), float(accel[2]),
            int(mode),
            des_c.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            tq.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            tdq.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
            ttau.ctypes.data_as(ctypes.POINTER(ctypes.c_double)),
        )
        return rc, tq, tdq, ttau

    def mit(self):
        arrays = tuple(np.empty(12) for _ in range(3))
        ptr = ctypes.POINTER(ctypes.c_double)
        if self._lib.zjt_model_mit(self._handle, *(a.ctypes.data_as(ptr) for a in arrays)):
            raise RuntimeError("Failed to read MIT command")
        return arrays

    def close(self):
        if getattr(self, "_handle", None):
            self._lib.zjt_model_destroy(self._handle)
            self._handle = None

    def __del__(self):
        self.close()


class MitServo:
    """Latch commands at the bus rate and close joint PD at the physics rate."""

    def __init__(self, limits):
        self.limits = limits
        self.started = None
        self.frame = None

    def latch(self, now, q, dq, tq, tdq, gains):
        if self.started is None:
            self.started = now
        kp, kd, ff = gains
        kp = kp * min(1.0, (now - self.started) / 0.35)
        tq = np.clip(tq, -3.14, 3.14)
        ff = np.clip(ff, -self.limits, self.limits)
        effort = np.abs(ff + kp * (tq - q) + kd * (tdq - dq))
        scale = self.limits / np.maximum(self.limits, effort)
        self.frame = tq, tdq, kp * scale, kd * scale, ff * scale

    def torque(self, q, dq):
        tq, tdq, kp, kd, ff = self.frame
        return np.clip(ff + kp * (tq - q) + kd * (tdq - dq), -self.limits, self.limits)


class ZjtMuJoCoPlant:
    def __init__(
        self,
        xml_path: Path,
        physics_hz: float,
        armature: float = -1.0,
        damping: float = -1.0,
        solref_timeconst: float = -1.0,
        integrator: str = "implicitfast",
    ):
        self.model = mujoco.MjModel.from_xml_path(str(xml_path))
        self.model.opt.timestep = 1.0 / physics_hz
        if integrator == "implicitfast":
            self.model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
        elif integrator == "implicit":
            self.model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICIT
        elif integrator == "RK4":
            self.model.opt.integrator = mujoco.mjtIntegrator.mjINT_RK4
        elif integrator == "euler":
            self.model.opt.integrator = mujoco.mjtIntegrator.mjINT_EULER
        # Align contact solver with zjt_pi_new_RT (elliptic cone + Newton + impratio=10)
        # so pi_12dof_release_v1.xml stays untouched for RL while avoiding PGS/0.001s contact chatter.
        self.model.opt.cone = mujoco.mjtCone.mjCONE_ELLIPTIC
        self.model.opt.impratio = 10.0
        self.model.opt.solver = mujoco.mjtSolver.mjSOL_NEWTON
        if solref_timeconst > 0.0:
            self.model.geom_solref[:, 0] = float(solref_timeconst)
            self.model.geom_solref[:, 1] = 1.0
        self.data = mujoco.MjData(self.model)

        # Match actuators by joint transmission target so both pi_12dof_release_v1.xml
        # and other Mini Pi MJCFs work automatically regardless of actuator naming.
        joint_to_act = {}
        for aid in range(self.model.nu):
            joint_to_act[int(self.model.actuator_trnid[aid, 0])] = aid

        self.qpos_adr = []
        self.dof_adr = []
        self.act_ids = []
        for jn in JOINT_NAMES_ZJT:
            jid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, jn)
            if jid < 0 or jid not in joint_to_act:
                raise RuntimeError(f"Missing joint or actuator for {jn} in {xml_path}")
            dof_i = int(self.model.jnt_dofadr[jid])
            if armature >= 0.0:
                self.model.dof_armature[dof_i] = float(armature)
            if damping >= 0.0:
                self.model.dof_damping[dof_i] = float(damping)
            self.qpos_adr.append(int(self.model.jnt_qposadr[jid]))
            self.dof_adr.append(dof_i)
            self.act_ids.append(int(joint_to_act[jid]))
        self.qpos_adr = np.array(self.qpos_adr, dtype=np.int32)
        self.dof_adr = np.array(self.dof_adr, dtype=np.int32)
        self.act_ids = np.array(self.act_ids, dtype=np.int32)

        sensor_aliases = {
            "quat": ("orientation", "imu_quat"),
            "gyro": ("angular-velocity", "imu_gyro"),
            "acc": ("linear-acceleration", "imu_acc"),
        }
        self.sensors = {}
        for key, names in sensor_aliases.items():
            sid = -1
            for sn in names:
                sid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SENSOR, sn)
                if sid >= 0:
                    break
            if sid < 0:
                raise RuntimeError(f"Missing IMU sensor ({'/'.join(names)}) in {xml_path}")
            self.sensors[key] = int(self.model.sensor_adr[sid])

    def _lowest_foot_z(self):
        lowest = math.inf
        for gname in ("r_foot_contact", "l_foot_contact"):
            gid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_GEOM, gname)
            if gid < 0:
                continue
            c = self.data.geom_xpos[gid]
            R = self.data.geom_xmat[gid].reshape(3, 3)
            sz = self.model.geom_size[gid]
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    for sz_s in (-1.0, 1.0):
                        corner = c + R @ (sz * np.array([sx, sy, sz_s]))
                        lowest = min(lowest, float(corner[2]))
        return lowest

    def reset(self, home_zjt=None):
        mujoco.mj_resetData(self.model, self.data)
        if home_zjt is not None:
            for i, adr in enumerate(self.qpos_adr):
                self.data.qpos[adr] = float(home_zjt[i])
        mujoco.mj_forward(self.model, self.data)
        low = self._lowest_foot_z()
        if math.isfinite(low):
            rjid = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "root")
            if rjid >= 0:
                radr = int(self.model.jnt_qposadr[rjid])
                self.data.qpos[radr + 2] -= low
                mujoco.mj_forward(self.model, self.data)

    def read(self):
        d = self.data
        q = np.array(d.qpos[self.qpos_adr], dtype=np.float64)
        dq = np.array(d.qvel[self.dof_adr], dtype=np.float64)
        tau = np.array(d.qfrc_actuator[self.dof_adr], dtype=np.float64)
        quat = np.array(d.sensordata[self.sensors["quat"]:self.sensors["quat"] + 4], dtype=np.float64)
        gyro = np.array(d.sensordata[self.sensors["gyro"]:self.sensors["gyro"] + 3], dtype=np.float64)
        accel = np.array(d.sensordata[self.sensors["acc"]:self.sensors["acc"] + 3], dtype=np.float64)
        return q, dq, tau, quat, gyro, accel

    def set_torque(self, tau_zjt):
        self.data.ctrl[self.act_ids] = tau_zjt

    def step(self):
        mujoco.mj_step(self.model, self.data)


def main():
    parser = argparse.ArgumentParser(description="MuJoCo Sim2Sim for non-RL ZJT model controller")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--lib", type=Path, default=DEFAULT_LIB)
    parser.add_argument("--physics-hz", type=float, default=1000.0)
    parser.add_argument("--armature", type=float, default=-1.0, help="Joint rotor inertia override (<0 keeps XML)")
    parser.add_argument("--damping", type=float, default=-1.0, help="Joint viscous damping override (<0 keeps XML)")
    parser.add_argument("--solref-timeconst", type=float, default=-1.0, help="Contact solref timeconst override (<=0 keeps XML)")
    parser.add_argument("--integrator", choices=["implicitfast", "implicit", "RK4", "euler"], default="implicitfast")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--no-hold", action="store_true", help="Let robot fall freely before activation")
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--console", action=argparse.BooleanOptionalAction, default=None,
                         help="Launch the PyQt5 console (default with the graphical simulator)")
    display.add_argument("--monitor", action="store_true", help="Also launch read-only web monitor (:8765)")
    parser.add_argument("--auto-mode", choices=list(MODE_MAP.keys()), default=None,
                        help="Automatically run reset (1.2s) then switch to this mode")
    parser.add_argument("--vx", type=float, default=0.0)
    parser.add_argument("--vy", type=float, default=0.0)
    parser.add_argument("--dyaw", type=float, default=0.0)
    parser.add_argument("--duration", type=float, default=0.0, help="Stop after N sim seconds (0=infinite)")
    args = parser.parse_args()

    if args.console is None:
        args.console = not args.headless and not args.monitor

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    control_hz = float(cfg.get("control_frequency", 250.0))
    hardware_hz = float(cfg.get("pd_ctrl_freq", 500.0))
    urdf_rel = cfg.get("urdf_path", "")
    urdf_path = str((args.config.parent / urdf_rel).resolve()) if urdf_rel else ""

    torque_limit = rbt_to_zjt(np.array(cfg.get("torque_limit", [21.0] * 12), dtype=np.float64))
    low_pd_en = bool(cfg.get("low_level_pd_enable", False))
    mit = MitServo(torque_limit) if cfg.get("mit_joint_pd", False) else None
    if mit and low_pd_en:
        raise ValueError("mit_joint_pd and low_level_pd_enable are mutually exclusive")
    gains = None
    low_kp = rbt_to_zjt(np.array(cfg.get("low_level_kp", [0.0] * 12), dtype=np.float64))
    low_kd = rbt_to_zjt(np.array(cfg.get("low_level_kd", [0.0] * 12), dtype=np.float64))
    rt_cfg = cfg.get("runtime", {})
    mon_host = str(rt_cfg.get("monitor_host", "127.0.0.1"))
    mon_port = int(rt_cfg.get("monitor_port", 19870))
    cmd_port = int(rt_cfg.get("cmd_port", 19871))

    cmd_cfg = cfg.get("commands", {})
    vx_lim = cmd_cfg.get("lin_vel_x", [-0.30, 0.40])
    vy_lim = cmd_cfg.get("lin_vel_y", [-0.20, 0.20])
    yaw_lim = cmd_cfg.get("ang_vel_z", [-0.40, 0.40])

    plant = ZjtMuJoCoPlant(
        args.xml,
        args.physics_hz,
        armature=args.armature,
        damping=args.damping,
        solref_timeconst=args.solref_timeconst,
        integrator=args.integrator,
    )
    plant.reset(np.zeros(12, dtype=np.float64))
    core = ModelControlCore(args.lib, 1.0 / control_hz, urdf_path)

    mon_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    cmd_sock.setblocking(False)
    try:
        cmd_sock.bind(("127.0.0.1", cmd_port))
        cmd_bound = True
    except OSError as exc:
        if args.console:
            parser.error(f"Cannot bind command port {cmd_port}: {exc}")
        cmd_bound = False

    mon_proc = None
    console_proc = None
    if args.console:
        if mon_host not in ("localhost", "127.0.0.1"):
            parser.error("--console requires a local runtime.monitor_host")
        print("[sim] Starting PyQt5 Console...", flush=True)
        console_proc = subprocess.Popen(
            ["bash", str(ROOT_DIR / "scripts/run_console.sh"), "--config", str(args.config.resolve())],
            start_new_session=True, env=CONSOLE_ENV,
        )
    if args.monitor:
        mon_script = ROOT_DIR / "apps" / "monitor" / "joint_monitor.py"
        if mon_script.exists():
            mon_proc = subprocess.Popen(
                [sys.executable, str(mon_script), "--config", str(args.config), "--udp-port", str(mon_port)],
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            print(f"[sim] Web monitor started at http://127.0.0.1:8765/ (UDP {mon_port})")

    control_decim = max(1, int(round(args.physics_hz / control_hz)))
    hw_decim = max(1, int(round(args.physics_hz / hardware_hz)))
    mon_decim = max(1, int(round(args.physics_hz / 50.0)))

    enabled = True
    armed_wait_reset = True
    mode = MODE_WAIT
    desired = np.zeros(15, dtype=np.float64)
    auto_switched = False
    if args.auto_mode is not None:
        armed_wait_reset = False
        mode = MODE_RESET if args.auto_mode != "wait" else MODE_WAIT

    def set_vel(vx, vy, dyaw):
        desired[0] = float(np.clip(vx, vx_lim[0], vx_lim[1]))
        desired[1] = float(np.clip(vy, vy_lim[0], vy_lim[1]))
        desired[2] = float(np.clip(dyaw, yaw_lim[0], yaw_lim[1]))
        desired[8] = desired[2]

    key_q = queue.Queue()
    stop_flag = False

    def handle_cmd(token: str):
        nonlocal enabled, armed_wait_reset, mode, stop_flag
        parts = ["stop"] if token == " " else token.strip().split()
        if not parts:
            return
        c = parts[0].lower()
        if c in ("stop", "esc"):
            stop_flag = True
        elif c in ("9", "enable"):
            enabled = True
            armed_wait_reset = True
            mode = MODE_WAIT
            print("[sim] Enabled (WAIT) -> press 'p' to reset")
        elif c in ("0", "disable"):
            enabled = False
            armed_wait_reset = False
            print(f"[sim] Disabled (dry-run, mode={MODE_NAMES.get(mode, mode)})")
        elif c in ("p", "reset"):
            armed_wait_reset = False
            mode = MODE_RESET
            print("[sim] Mode -> RESET")
        elif c in ("w", "walk"):
            if enabled and armed_wait_reset:
                print("[sim] Press 'p' to reset first")
            else:
                mode = MODE_WALK
                print("[sim] Mode -> WALK")
        elif c in ("t", "stand"):
            if enabled and armed_wait_reset:
                print("[sim] Press 'p' to reset first")
            else:
                mode = MODE_STAND
                print("[sim] Mode -> STAND (WBC)")
        elif c in ("i", "ik"):
            if enabled and armed_wait_reset:
                print("[sim] Press 'p' to reset first")
            else:
                mode = MODE_IK
                print("[sim] Mode -> IK")
        elif c in ("s", "sin"):
            if enabled and armed_wait_reset:
                print("[sim] Press 'p' to reset first")
            else:
                mode = MODE_SIN
                print("[sim] Mode -> SIN")
        elif c == "wait":
            mode = MODE_WAIT
            print("[sim] Mode -> WAIT")
        elif c == "u":
            set_vel(desired[0] + 0.05, desired[1], desired[8])
        elif c == "j":
            set_vel(desired[0] - 0.05, desired[1], desired[8])
        elif c == "h":
            set_vel(desired[0], desired[1] + 0.05, desired[8])
        elif c == "k":
            set_vel(desired[0], desired[1] - 0.05, desired[8])
        elif c == "y":
            set_vel(desired[0], desired[1], desired[8] + 0.10)
        elif c == "o":
            set_vel(desired[0], desired[1], desired[8] - 0.10)
        elif c == "x":
            set_vel(0.0, 0.0, 0.0)
        elif c == "vel" and len(parts) >= 4:
            set_vel(float(parts[1]), float(parts[2]), float(parts[3]))

    def viewer_key_cb(keycode):
        if keycode == 256:
            key_q.put("esc")
        elif keycode == 32:
            key_q.put(" ")
        elif 32 <= keycode < 127:
            key_q.put(chr(keycode))

    term = NonBlockingTerminal(enabled=not args.headless)
    viewer = None
    if not args.headless:
        try:
            from mujoco import viewer as mj_viewer
            viewer = mj_viewer.launch_passive(plant.model, plant.data, key_callback=viewer_key_cb)
        except Exception as exc:
            print(f"[sim] Viewer unavailable ({exc}), running headless.")

    print(
        f"[sim] ModelControl MuJoCo ready: physics={args.physics_hz:.0f}Hz, ctrl={control_hz:.0f}Hz, "
        f"hw={hardware_hz:.0f}Hz, mode={MODE_NAMES.get(mode, mode)}"
    )
    if args.auto_mode is None:
        print("[sim] Keys: p=Reset, w=Walk, t=Stand(WBC), i=IK, s=Sin, u/j/h/k/y/o/x=Vel, 9/0=Enable/Disable, Space/Esc=Quit")

    tq = np.zeros(12, dtype=np.float64)
    tdq = np.zeros(12, dtype=np.float64)
    ttau = np.zeros(12, dtype=np.float64)
    nonfinite_steps = 0
    step_idx = 0
    sim_time = 0.0
    t_wall_start = time.monotonic()

    try:
        while not stop_flag:
            if viewer is not None and not viewer.is_running():
                break
            if args.duration > 0.0 and sim_time >= args.duration:
                break

            while not key_q.empty():
                handle_cmd(key_q.get_nowait())
            tk = term.read_key()
            if tk is not None:
                handle_cmd(tk)
            if cmd_bound:
                while True:
                    try:
                        data, _ = cmd_sock.recvfrom(256)
                        handle_cmd(data.decode("utf-8", errors="ignore"))
                    except BlockingIOError:
                        break

            if args.auto_mode is not None and not auto_switched and args.auto_mode not in ("wait", "reset"):
                if sim_time >= 1.2:
                    mode = MODE_MAP[args.auto_mode]
                    set_vel(args.vx, args.vy, args.dyaw)
                    auto_switched = True
                    print(f"[sim] t={sim_time:.2f}s -> auto mode {args.auto_mode.upper()} (vx={desired[0]:.2f})")

            q, dq, tau, quat, gyro, accel = plant.read()
            roll, pitch, yaw = quat_to_rpy(quat)

            if step_idx % control_decim == 0:
                rc, tq, tdq, ttau = core.step(q, dq, tau, roll, pitch, yaw, gyro, accel, mode, desired)
                if mit:
                    gains = core.mit()
                    if not all(np.isfinite(a).all() for a in (*gains, tq, tdq)):
                        rc = -2
                if rc != 0:
                    gains = None
                    nonfinite_steps += 1
                    ttau[:] = 0.0

            active = enabled and not armed_wait_reset
            if mit:
                if active and gains is not None:
                    if step_idx % hw_decim == 0 or mit.frame is None:
                        mit.latch(sim_time, q, dq, tq, tdq, gains)
                    plant.set_torque(mit.torque(q, dq))
                else:
                    mit.started = mit.frame = None
                    plant.set_torque(np.zeros(12))
            elif step_idx % hw_decim == 0:
                if active:
                    cmd_tau = ttau.copy()
                    if low_pd_en:
                        cmd_tau += low_kp * (tq - q) + low_kd * (tdq - dq)
                    cmd_tau = np.clip(cmd_tau, -torque_limit, torque_limit)
                    plant.set_torque(cmd_tau)
                else:
                    plant.set_torque(np.zeros(12, dtype=np.float64))

            if active or args.no_hold:
                plant.step()
            else:
                mujoco.mj_forward(plant.model, plant.data)

            if step_idx % mon_decim == 0:
                if console_proc is not None and console_proc.poll() is not None:
                    if console_proc.returncode:
                        print(f"[sim] Console exited ({console_proc.returncode}). Run ./pi console for details.",
                              file=sys.stderr)
                    console_proc = None
                st_name = f"{'ACTIVE' if active else 'DRYRUN'}_{MODE_NAMES.get(mode, 'UNK')}"
                for payload in (
                    {"type": "state", "q": zjt_to_rbt(q).tolist(), "dq": zjt_to_rbt(dq).tolist(), "tau": zjt_to_rbt(tau).tolist()},
                    {"type": "imu", "quat": quat.tolist(), "gyro": gyro.tolist(), "accel": accel.tolist()},
                    {"type": "enable", "enabled": active, "state": st_name,
                     "cmd_vel": [float(desired[0]), float(desired[1]), float(desired[8])]},
                    {"type": "target" if active else "dry_target", "state": st_name, "q": zjt_to_rbt(tq).tolist(),
                     "dq": zjt_to_rbt(tdq).tolist(), "tau": zjt_to_rbt(ttau).tolist()},
                ):
                    try:
                        mon_sock.sendto(json.dumps(payload).encode("utf-8"), (mon_host, mon_port))
                    except OSError:
                        pass

            step_idx += 1
            sim_time = step_idx / args.physics_hz

            if viewer is not None and step_idx % 16 == 0:
                viewer.sync()
            if viewer is not None or args.console:
                sleep_dt = sim_time - (time.monotonic() - t_wall_start)
                if sleep_dt > 0.0:
                    time.sleep(sleep_dt)
                elif sleep_dt < -0.05:
                    # Drop wall-clock debt after window drag/stall so playback never fast-forwards.
                    t_wall_start = time.monotonic() - sim_time

        base_bid = mujoco.mj_name2id(plant.model, mujoco.mjtObj.mjOBJ_BODY, "base_link")
        base_z = float(plant.data.xpos[base_bid, 2]) if base_bid >= 0 else float(plant.data.qpos[2])
        print(
            f"[sim] Done: sim_time={sim_time:.2f}s, mode={MODE_NAMES.get(mode, mode)}, "
            f"base_z={base_z:.3f}m, nonfinite_steps={nonfinite_steps}"
        )
        return 0 if nonfinite_steps == 0 else 2
    finally:
        term.restore()
        if viewer is not None:
            viewer.close()
        if mon_proc is not None:
            mon_proc.terminate()
        cmd_sock.close()
        mon_sock.close()
        core.close()


if __name__ == "__main__":
    sys.exit(main())
