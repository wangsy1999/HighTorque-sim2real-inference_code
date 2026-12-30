#!/usr/bin/env python3
# Copyright (c) 2026 Siyuan Wang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

"""ROS-independent MuJoCo Sim2Sim runner backed by the exact C++ PolicyCore.

Executes the exact same compiled C++ observation packing, history stacking,
smoothstep reset interpolation, action scaling/clipping, and PD torque logic
used on the physical Mini Pi robot, paired with ONNXRuntime + MuJoCo.

Default mode is interactive MANUAL control (robot spawns upright in STANDBY):
    ./pi sim

Examples:
    # Interactive manual control (default: upright STANDBY, press Enter to toggle RUNNING)
    ./pi sim

    # Interactive manual control + ROS-free web joint/IMU monitor (http://127.0.0.1:8765/)
    ./pi sim --monitor

    # Auto-run at vx=0.3 m/s with 3D viewer
    ./pi sim --auto-run --vx 0.3

    # Headless 10s verification rollout (no GUI required)
    ./pi sim --headless --auto-run --vx 0.3 --duration 10
"""

import argparse
from collections import deque
import math
import os
from pathlib import Path
import select
import struct
import sys
import termios
import threading
import time
import tty

# Prefer X11/XWayland before importing mujoco/glfw when $DISPLAY is available,
# avoiding Wayland libdecor & EGL 0x502 warnings on GNOME Wayland desktops.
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

ROOT_DIR = Path(__file__).resolve().parent.parent.parent
SIM2SIM_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SIM2SIM_DIR))

from policy_core_py import PolicyCoreBinding

# GLFW keycodes passed to MuJoCo passive viewer key_callback
GLFW_KEY_ESCAPE = 256
GLFW_KEY_ENTER = 257
GLFW_KEY_RIGHT = 262
GLFW_KEY_LEFT = 263
GLFW_KEY_DOWN = 264
GLFW_KEY_UP = 265
GLFW_KEY_KP_2 = 322
GLFW_KEY_KP_4 = 324
GLFW_KEY_KP_5 = 325
GLFW_KEY_KP_6 = 326
GLFW_KEY_KP_7 = 327
GLFW_KEY_KP_8 = 328
GLFW_KEY_KP_9 = 329
GLFW_KEY_KP_ENTER = 335


class NonBlockingTerminal:
    """Optional non-blocking single-key reader when stdin is an interactive TTY."""

    def __init__(self, enabled=True):
        self.active = False
        self._fd = None
        self._old_attrs = None
        if enabled and sys.stdin.isatty():
            try:
                self._fd = sys.stdin.fileno()
                self._old_attrs = termios.tcgetattr(self._fd)
                tty.setcbreak(self._fd)
                self.active = True
            except termios.error:
                self.active = False

    def read_key(self):
        if not self.active:
            return None
        readable, _, _ = select.select([sys.stdin], [], [], 0.0)
        if not readable:
            return None
        ch = sys.stdin.read(1)
        if ch == "\x1b":
            # Parse ANSI arrow key escape sequences (e.g. \x1b[A)
            r2, _, _ = select.select([sys.stdin], [], [], 0.005)
            if r2:
                ch2 = sys.stdin.read(1)
                if ch2 == "[":
                    r3, _, _ = select.select([sys.stdin], [], [], 0.005)
                    if r3:
                        ch3 = sys.stdin.read(1)
                        return {"A": "UP", "B": "DOWN", "C": "RIGHT", "D": "LEFT"}.get(ch3)
            return "ESC"
        return ch

    def restore(self):
        if self.active and self._old_attrs is not None:
            try:
                termios.tcsetattr(self._fd, termios.TCSADRAIN, self._old_attrs)
            except termios.error:
                pass
            self.active = False


class LinuxGamepadReader:
    """Zero-dependency Linux /dev/input/js* reader matching the robot Xbox 360 mapping."""

    JS_EVENT_BUTTON = 0x01
    JS_EVENT_AXIS = 0x02
    JS_EVENT_INIT = 0x80
    EVENT_FMT = "IhBB"
    EVENT_SIZE = struct.calcsize(EVENT_FMT)

    def __init__(self, device="/dev/input/js0"):
        self.device = device
        self.fd = None
        self.axes = {}
        self.buttons = {}
        self.prev_buttons = {}
        self.active = False
        if device and os.path.exists(device):
            try:
                self.fd = os.open(device, os.O_RDONLY | os.O_NONBLOCK)
                self.active = True
            except OSError:
                self.fd = None

    def poll(self):
        """Read all queued joystick events; returns set of newly pressed button indices."""
        if not self.active or self.fd is None:
            return set()
        rising = set()
        while True:
            try:
                raw = os.read(self.fd, self.EVENT_SIZE)
                if len(raw) < self.EVENT_SIZE:
                    break
            except BlockingIOError:
                break
            except OSError:
                self.close()
                break
            _ts, value, ev_type, number = struct.unpack(self.EVENT_FMT, raw)
            is_init = bool(ev_type & self.JS_EVENT_INIT)
            base_type = ev_type & ~self.JS_EVENT_INIT
            if base_type == self.JS_EVENT_BUTTON:
                pressed = bool(value)
                was_pressed = self.buttons.get(number, False)
                self.buttons[number] = pressed
                if pressed and not was_pressed and not is_init:
                    rising.add(number)
            elif base_type == self.JS_EVENT_AXIS:
                self.axes[number] = max(-1.0, min(1.0, value / 32767.0))
        return rising

    def stick_velocity(self, vx_min, vx_max, vy_min, vy_max, vyaw_min, vyaw_max, deadzone=0.10):
        """Return (has_nonzero, vx, vy, vyaw) from Xbox 360 sticks (left Y/X, right X)."""
        if not self.active:
            return False, 0.0, 0.0, 0.0
        # Linux js0 reports left-stick up as negative (-1.0), left as negative (-1.0)
        sx = -self.axes.get(1, 0.0)
        sy = -self.axes.get(0, 0.0)
        syaw = -self.axes.get(3, 0.0)
        sx = 0.0 if abs(sx) < deadzone else sx
        sy = 0.0 if abs(sy) < deadzone else sy
        syaw = 0.0 if abs(syaw) < deadzone else syaw
        if sx == 0.0 and sy == 0.0 and syaw == 0.0:
            return False, 0.0, 0.0, 0.0
        vx = sx * vx_max if sx >= 0.0 else -sx * vx_min
        vy = sy * vy_max if sy >= 0.0 else -sy * vy_min
        vyaw = syaw * vyaw_max if syaw >= 0.0 else -syaw * vyaw_min
        return True, vx, vy, vyaw

    def close(self):
        if self.fd is not None:
            try:
                os.close(self.fd)
            except OSError:
                pass
            self.fd = None
        self.active = False


def resolve_onnx_path(config_path: Path, policy_name: str, explicit_onnx: Path | None) -> Path:
    if explicit_onnx is not None:
        return explicit_onnx.resolve()

    models_dir = config_path.resolve().parent.parent / "models"
    candidates = []
    if policy_name:
        p = Path(policy_name)
        base_dir = p.parent if p.is_absolute() else models_dir
        if p.suffix.lower() == ".onnx":
            candidates.append(p if p.is_absolute() else base_dir / p)
        else:
            stem = p.stem
            if stem.endswith("_rk3588"):
                candidates.append(base_dir / f"{stem[:-len('_rk3588')]}.onnx")
            candidates.append(base_dir / f"{stem}.onnx")
            if stem.endswith("_rk3588"):
                candidates.append(models_dir / f"{stem[:-len('_rk3588')]}.onnx")
            candidates.append(models_dir / f"{stem}.onnx")
    for cand in candidates:
        if cand.is_file():
            return cand.resolve()
    raise FileNotFoundError(
        f"Cannot find ONNX policy matching policy_path='{policy_name}' in {models_dir}. "
        "Pass --onnx /path/to/policy.onnx explicitly."
    )


def _mj_joint_name(joint_name: str) -> str:
    return joint_name if joint_name.endswith("_joint") else f"{joint_name}_joint"


def resolve_sim_bindings(model, mj_joint_names):
    """Resolve actuator IDs (by joint transmission) and IMU sensor names for any Mini Pi MJCF."""
    joint_to_act = {int(model.actuator_trnid[aid, 0]): aid for aid in range(model.nu)}
    act_ids = []
    for name in mj_joint_names:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, name)
        if jid < 0 or jid not in joint_to_act:
            raise RuntimeError(f"Missing joint or actuator for {name}")
        act_ids.append(int(joint_to_act[jid]))

    sensor_aliases = {
        "quat": ("orientation", "imu_quat"),
        "gyro": ("angular-velocity", "imu_gyro"),
        "acc": ("linear-acceleration", "imu_acc"),
    }
    sensors = {}
    for key, names in sensor_aliases.items():
        found = None
        for sn in names:
            if mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SENSOR, sn) >= 0:
                found = sn
                break
        if found is None:
            raise RuntimeError(f"Missing IMU sensor ({'/'.join(names)})")
        sensors[key] = found
    return np.array(act_ids, dtype=np.int32), sensors


def read_sim_state(data, mj_joint_names, sensors):
    """Read joint positions/velocities and IMU state using MuJoCo named access."""
    n = len(mj_joint_names)
    q = np.empty(n, dtype=np.float64)
    dq = np.empty(n, dtype=np.float64)
    for i, name in enumerate(mj_joint_names):
        jnt = data.joint(name)
        q[i] = float(jnt.qpos[0])
        dq[i] = float(jnt.qvel[0])

    # MuJoCo framequat sensor is [w, x, y, z]; gyro & accelerometer are in imu site (body) frame
    quat_wxyz = data.sensor(sensors["quat"]).data.copy()
    ang_vel = data.sensor(sensors["gyro"]).data.copy()
    lin_acc = data.sensor(sensors["acc"]).data.copy()
    base_pos = data.body("base_link").xpos.copy()
    base_vel_world = data.body("base_link").cvel[3:6].copy()
    return q, dq, quat_wxyz, ang_vel, lin_acc, base_pos, base_vel_world


def write_sim_torques(data, act_ids, torques):
    data.ctrl[act_ids] = torques


def reset_sim_pose(model, data, mj_joint_names, default_dof_pos):
    mujoco.mj_resetData(model, data)
    for i, name in enumerate(mj_joint_names):
        data.joint(name).qpos[0] = float(default_dof_pos[i])
        data.joint(name).qvel[0] = 0.0
    mujoco.mj_forward(model, data)
    # Place feet flush on the floor when foot contact boxes & freejoint "root" exist (e.g. Pi_S XML).
    rjid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, "root")
    if rjid >= 0:
        lowest = math.inf
        for gname in ("r_foot_contact", "l_foot_contact"):
            gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, gname)
            if gid < 0:
                continue
            c = data.geom_xpos[gid]
            R = data.geom_xmat[gid].reshape(3, 3)
            sz = model.geom_size[gid]
            for sx in (-1.0, 1.0):
                for sy in (-1.0, 1.0):
                    for sz_s in (-1.0, 1.0):
                        lowest = min(lowest, float((c + R @ (sz * np.array([sx, sy, sz_s])))[2]))
        if math.isfinite(lowest):
            radr = int(model.jnt_qposadr[rjid])
            data.qpos[radr + 2] -= lowest
            mujoco.mj_forward(model, data)


def push_to_web_monitor(monitor, q, dq, tau, quat_wxyz, ang_vel, lin_acc, target, state_name, enabled, cmd):
    if monitor is None:
        return
    monitor.on_imu(quat=quat_wxyz.tolist(), gyro=ang_vel.tolist(), accel=lin_acc.tolist())
    monitor.on_enable(enabled=enabled, state=state_name, cmd_vel=[float(cmd[0]), float(cmd[1]), float(cmd[2])])
    if target is not None:
        if enabled:
            monitor.on_target(target.tolist())
        else:
            monitor.on_dry_target(target.tolist())
    monitor.on_state(q.tolist(), dq.tolist(), tau.tolist())


def map_glfw_keycode_to_action(keycode: int):
    """Map MuJoCo 3D viewer keycodes to control actions without clashing with MuJoCo hotkeys."""
    if keycode in (GLFW_KEY_ENTER, GLFW_KEY_KP_ENTER):
        return "TOGGLE_RUN"
    if keycode in (GLFW_KEY_UP, ord("I"), GLFW_KEY_KP_8):
        return "VX_UP"
    if keycode in (GLFW_KEY_DOWN, ord("K"), GLFW_KEY_KP_2):
        return "VX_DOWN"
    if keycode in (GLFW_KEY_LEFT, ord("J"), GLFW_KEY_KP_4):
        return "VY_LEFT"
    if keycode in (GLFW_KEY_RIGHT, ord("L"), GLFW_KEY_KP_6):
        return "VY_RIGHT"
    if keycode in (ord("U"), GLFW_KEY_KP_7):
        return "YAW_LEFT"
    if keycode in (ord("O"), GLFW_KEY_KP_9):
        return "YAW_RIGHT"
    if keycode in (ord("X"), GLFW_KEY_KP_5):
        return "CMD_ZERO"
    if keycode == ord("M"):
        return "RESET_SMOOTH"
    if keycode == ord("B"):
        return "RESPAWN"
    if keycode == ord("N"):
        return "RELAX"
    if keycode == GLFW_KEY_ESCAPE:
        return "QUIT"
    return None


def map_terminal_key_to_action(key: str):
    """Map terminal stdin keys to control actions."""
    if key in (" ", "ESC"):
        return "QUIT"
    if key in ("\r", "\n", "r", "R"):
        return "TOGGLE_RUN"
    if key in ("p", "P", "m", "M"):
        return "RESET_SMOOTH"
    if key in ("0", "n", "N"):
        return "RELAX"
    if key in ("b", "B"):
        return "RESPAWN"
    if key in ("w", "W", "i", "I", "UP"):
        return "VX_UP"
    if key in ("s", "S", "k", "K", "DOWN"):
        return "VX_DOWN"
    if key in ("a", "A", "j", "J", "LEFT"):
        return "VY_LEFT"
    if key in ("d", "D", "l", "L", "RIGHT"):
        return "VY_RIGHT"
    if key in ("q", "Q", "u", "U"):
        return "YAW_LEFT"
    if key in ("e", "E", "o", "O"):
        return "YAW_RIGHT"
    if key in ("x", "X"):
        return "CMD_ZERO"
    return None


def update_viewer_hud(viewer, state_name, cmd, base_pos, base_vel_world, ang_vel, tilt_rad, peak_tau):
    if viewer is None or not hasattr(viewer, "set_texts"):
        return
    left = (
        "State\n"
        "Cmd (vx, vy, vyaw)\n"
        "Vel (vx, vy, vyaw)\n"
        "Base Z / Tilt\n"
        "Peak |tau|\n"
        "3D Window Keys"
    )
    right = (
        f"{state_name}\n"
        f"{cmd[0]:+.2f}, {cmd[1]:+.2f}, {cmd[2]:+.2f}\n"
        f"{base_vel_world[0]:+.2f}, {base_vel_world[1]:+.2f}, {ang_vel[2]:+.2f}\n"
        f"{base_pos[2]:.3f} m  /  {math.degrees(tilt_rad):.1f} deg\n"
        f"{peak_tau:.1f} Nm\n"
        "Enter:Run/Standby  Arrows/IJKL:Move  U/O:Turn  X:Stop  B:Respawn  N:Relax"
    )
    try:
        viewer.set_texts(
            (
                mujoco.mjtFontScale.mjFONTSCALE_100,
                mujoco.mjtGridPos.mjGRID_TOPLEFT,
                left,
                right,
            )
        )
    except Exception:
        pass


def build_arg_parser():
    default_cfg = ROOT_DIR / "apps" / "locomotion" / "config" / "pi_locomotion.json"
    default_xml = SIM2SIM_DIR / "assets" / "zjt_pi" / "Pi_S_12L0A0G0H0W_261103.xml"

    parser = argparse.ArgumentParser(
        description="ROS-independent Mini Pi MuJoCo Sim2Sim backed by compiled C++ PolicyCore."
    )
    parser.add_argument("--config", type=Path, default=default_cfg, help="Path to JSON config file")
    parser.add_argument("--xml", type=Path, default=default_xml, help="Path to Mini Pi MJCF XML")
    parser.add_argument("--onnx", type=Path, default=None, help="Override ONNX policy file path")
    parser.add_argument("--lib", type=Path, default=None, help="Override libhightorque_policy_core.so path")

    parser.add_argument("--headless", action="store_true", help="Run without MuJoCo GUI viewer")
    parser.add_argument("--duration", type=float, default=0.0, help="Stop after N sim seconds (0=infinite)")
    parser.add_argument("--no-realtime", action="store_true", help="Run as fast as possible (default in --headless)")

    parser.add_argument("--auto-run", action="store_true", help="Auto smoothstep reset -> RUNNING")
    parser.add_argument("--instant-stand", action="store_true", help="With --auto-run, jump directly into RUNNING")
    parser.add_argument("--start-relaxed", action="store_true", help="Start in IDLE (motors relaxed)")
    parser.add_argument("--vx", type=float, default=0.0, help="Initial forward velocity command [m/s]")
    parser.add_argument("--vy", type=float, default=0.0, help="Initial lateral velocity command [m/s]")
    parser.add_argument("--vyaw", type=float, default=0.0, help="Initial yaw rate command [rad/s]")
    parser.add_argument("--vel-step", type=float, default=0.1, help="Velocity increment per keypress")

    parser.add_argument("--joy-dev", default="/dev/input/js0", help="Linux joystick device (default: /dev/input/js0)")
    parser.add_argument("--no-joy", action="store_true", help="Disable Linux joystick polling")
    parser.add_argument("--no-track-camera", action="store_true", help="Disable camera following robot base")

    parser.add_argument("--effort-limit", type=float, default=21.0, help="Torque clamp [Nm] (<=0 disables)")
    parser.add_argument("--armature", type=float, default=0.01, help="Joint rotor inertia override (<0 keeps XML)")
    parser.add_argument(
        "--integrator",
        choices=("implicitfast", "xml"),
        default="implicitfast",
        help="MuJoCo integrator (default: implicitfast, matching Isaac Lab MJWarp training)",
    )
    parser.add_argument("--no-sensor-noise", action="store_true", help="Disable MuJoCo sensor noise flag")
    parser.add_argument("--no-tilt-protect", action="store_true", help="Disable automatic tilt protection stop")

    parser.add_argument("--monitor", action="store_true", help="Start built-in ROS-free web joint/IMU monitor")
    parser.add_argument("--monitor-host", default="127.0.0.1", help="Web monitor bind host")
    parser.add_argument("--monitor-port", type=int, default=8765, help="Web monitor bind port")
    parser.add_argument("--record-dir", type=Path, default=Path.home() / "logs", help="CSV recording directory")
    return parser


def main():
    args = build_arg_parser().parse_args()

    core = PolicyCoreBinding(args.config, lib_path=args.lib)
    onnx_path = resolve_onnx_path(args.config, core.policy_name, args.onnx)
    xml_path = args.xml.resolve()
    if not xml_path.is_file():
        raise FileNotFoundError(f"MJCF model not found: {xml_path}")

    ort_sess = ort.InferenceSession(str(onnx_path), providers=["CPUExecutionProvider"])
    ort_input_name = ort_sess.get_inputs()[0].name
    ort_input_shape = ort_sess.get_inputs()[0].shape
    expected_obs = ort_input_shape[-1] if ort_input_shape else core.obs_dim
    if isinstance(expected_obs, int) and expected_obs != core.obs_dim:
        raise ValueError(f"ONNX input dim ({expected_obs}) != PolicyCore obs_dim ({core.obs_dim})")

    def onnx_infer(obs_1d: np.ndarray) -> np.ndarray:
        inp = obs_1d.reshape(1, -1).astype(np.float32, copy=False)
        out = ort_sess.run(None, {ort_input_name: inp})[0]
        return np.asarray(out, dtype=np.float32).reshape(-1)

    model = mujoco.MjModel.from_xml_path(str(xml_path))
    if args.integrator == "implicitfast":
        model.opt.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    if args.no_sensor_noise:
        noise_bit = getattr(mujoco.mjtEnableBit, "mjENBL_SENSORNOISE", None)
        if noise_bit is not None:
            model.opt.enableflags &= ~noise_bit

    mj_joint_names = [_mj_joint_name(name) for name in core.joint_names]
    act_ids, sim_sensors = resolve_sim_bindings(model, mj_joint_names)
    if args.armature >= 0.0:
        for name in mj_joint_names:
            model.joint(name).armature[0] = float(args.armature)

    data = mujoco.MjData(model)
    reset_sim_pose(model, data, mj_joint_names, core.default_dof_pos)

    web_monitor = None
    if args.monitor:
        sys.path.insert(0, str(ROOT_DIR))
        from apps.monitor.joint_monitor import JointMonitor

        web_monitor = JointMonitor(
            host=args.monitor_host,
            port=args.monitor_port,
            rate_hz=core.rl_freq,
            record_dir=args.record_dir,
            joint_names=core.joint_names,
            kp=core.kp.tolist(),
            kd=core.kd.tolist(),
        )
        web_monitor.start()

    gamepad = None if (args.headless or args.no_joy) else LinuxGamepadReader(args.joy_dev)

    sim_dt = float(model.opt.timestep)
    pd_dt = 1.0 / core.pd_freq
    rl_dt = 1.0 / core.rl_freq
    substeps_per_pd = max(1, int(round(pd_dt / sim_dt)))
    pd_per_rl = max(1, int(round(rl_dt / (substeps_per_pd * sim_dt))))
    effective_rl_dt = substeps_per_pd * pd_per_rl * sim_dt

    print("=== HighTorque Mini Pi ROS-Free Sim2Sim (Shared C++ PolicyCore) ===", flush=True)
    print(f"  PolicyCore lib : {core.lib_path}", flush=True)
    print(f"  Config JSON    : {args.config.resolve()}", flush=True)
    print(f"  ONNX Policy    : {onnx_path} (obs={core.obs_dim}, actions={core.num_actions})", flush=True)
    print(f"  MJCF Model     : {xml_path}", flush=True)
    print(
        f"  Timing         : sim_dt={sim_dt*1000:.2f}ms, PD={1.0/(substeps_per_pd*sim_dt):.0f}Hz "
        f"({substeps_per_pd} substeps), RL={1.0/effective_rl_dt:.1f}Hz ({pd_per_rl} PD ticks)",
        flush=True,
    )
    print(
        f"  Physics        : integrator={args.integrator}, effort_limit={args.effort_limit}Nm, "
        f"armature={args.armature}",
        flush=True,
    )
    if gamepad and gamepad.active:
        print(
            f"  Gamepad        : {args.joy_dev} (A=STANDBY<->RUNNING, X=reset, Y=respawn, "
            "BACK=relax, LeftStick=vx/vy, RightStick=vyaw)",
            flush=True,
        )
    if not args.headless:
        print(
            "  3D Window Keys : Enter=STANDBY<->RUNNING | Arrows or I/J/K/L=vx/vy | U/O=vyaw | "
            "X=stop vel | M=smooth reset | B=respawn upright | N=relax | Esc=quit",
            flush=True,
        )
        print(
            "  Terminal Keys  : R/Enter=STANDBY<->RUNNING | W/S/A/D/Q/E=vel | X=stop | "
            "P=reset | B=respawn | 0=relax | Space=quit",
            flush=True,
        )

    cmd = np.array([args.vx, args.vy, args.vyaw], dtype=np.float64)
    core.set_command(cmd[0], cmd[1], cmd[2])

    q, dq, quat_wxyz, ang_vel, lin_acc, base_pos, base_vel_world = read_sim_state(data, mj_joint_names, sim_sensors)
    core.set_sensor(q, dq, quat_wxyz, ang_vel)

    target_pos = core.default_dof_pos.copy()
    motor_active = False
    damping_only = True
    kp_ramp_start = None
    kp_ramp_dur = 0.35

    def enter_standing_standby(sim_t_now: float):
        nonlocal motor_active, damping_only, kp_ramp_start, target_pos
        q_now, dq_now, quat_now, w_now, _, _, _ = read_sim_state(data, mj_joint_names, sim_sensors)
        core.set_sensor(q_now, dq_now, quat_now, w_now)
        core.begin_reset(sim_t_now)
        core.step(sim_t_now + 10.0, None)  # finish reset immediately into STANDBY
        target_pos = core.default_dof_pos.copy()
        motor_active = True
        damping_only = False
        kp_ramp_start = sim_t_now - kp_ramp_dur  # full kp immediately when spawning upright

    if args.auto_run:
        if args.instant_stand:
            enter_standing_standby(0.0)
            core.toggle_running()
            core.set_command(cmd[0], cmd[1], cmd[2])
            print(f"[auto-run] Started directly in RUNNING with cmd=({cmd[0]:.2f}, {cmd[1]:.2f}, {cmd[2]:.2f})", flush=True)
        else:
            dur = core.begin_reset(0.0)
            motor_active = True
            damping_only = False
            kp_ramp_start = 0.0
            print(f"[auto-run] Starting smoothstep reset ({dur:.2f}s) -> STANDBY -> RUNNING", flush=True)
    elif not args.start_relaxed:
        # Interactive manual default: stand upright in STANDBY waiting for Enter/R/A
        enter_standing_standby(0.0)
        print("[manual] Robot standing in STANDBY. Press Enter (in 3D window) or R (in terminal) to start RUNNING.", flush=True)
    else:
        print("[manual] Started relaxed in IDLE. Press M/P to reset.", flush=True)

    pending_actions = deque()
    action_lock = threading.Lock()

    def viewer_key_callback(keycode: int):
        act = map_glfw_keycode_to_action(keycode)
        if act is not None:
            with action_lock:
                pending_actions.append(act)

    realtime = (not args.headless) and (not args.no_realtime)
    term = NonBlockingTerminal(enabled=not args.headless)

    viewer_ctx = None
    viewer = None
    if not args.headless:
        from mujoco import viewer as mj_viewer

        viewer_ctx = mj_viewer.launch_passive(
            model,
            data,
            key_callback=viewer_key_callback,
            show_left_ui=False,
            show_right_ui=False,
        )
        viewer = viewer_ctx.__enter__()
        viewer.cam.distance = 1.4
        viewer.cam.elevation = -18.0
        viewer.cam.azimuth = 135.0
        viewer.cam.lookat[:] = [base_pos[0], base_pos[1], 0.32]

    max_tilt_seen = 0.0
    min_base_z = float(base_pos[2])
    max_torque_seen = 0.0
    vel_samples = []
    tilt_tripped = False
    rl_steps = 0
    wall_start = time.monotonic()
    quit_requested = False
    joy_driving = False

    def clamp_and_apply_cmd():
        # Clamp mirror matches YAML ranges (PolicyCore also clamps internally)
        core.set_command(cmd[0], cmd[1], cmd[2])

    def handle_action(act: str, sim_t_now: float):
        nonlocal motor_active, damping_only, kp_ramp_start, quit_requested, target_pos, joy_driving
        if act == "QUIT":
            print("[ctrl] Exit requested.", flush=True)
            quit_requested = True
            return
        if act == "RESET_SMOOTH":
            q_now, dq_now, quat_now, w_now, _, _, _ = read_sim_state(data, mj_joint_names, sim_sensors)
            core.set_sensor(q_now, dq_now, quat_now, w_now)
            dur = core.begin_reset(sim_t_now)
            motor_active = True
            damping_only = False
            kp_ramp_start = sim_t_now
            print(f"[ctrl] Smoothstep reset -> STANDBY ({dur:.2f}s)", flush=True)
            return
        if act == "RESPAWN":
            reset_sim_pose(model, data, mj_joint_names, core.default_dof_pos)
            cmd[:] = 0.0
            enter_standing_standby(float(data.time))
            print("[ctrl] Respawned upright in STANDBY.", flush=True)
            return
        if act == "RELAX":
            core.reset_to_idle()
            motor_active = False
            damping_only = True
            print("[ctrl] Motors relaxed (damping only), state -> IDLE.", flush=True)
            return
        if act == "TOGGLE_RUN":
            if core.state == PolicyCoreBinding.STATE_IDLE:
                enter_standing_standby(sim_t_now)
            if core.toggle_running():
                clamp_and_apply_cmd()
                print(
                    f"[ctrl] State -> {core.state_name} | cmd=({cmd[0]:+.2f}, {cmd[1]:+.2f}, {cmd[2]:+.2f})",
                    flush=True,
                )
            else:
                print(f"[ctrl] Waiting for reset to finish (state={core.state_name}).", flush=True)
            return

        # Velocity commands: auto-enter RUNNING from STANDBY for seamless driving
        vx_min, vx_max, vy_min, vy_max, vyaw_min, vyaw_max = core.cmd_limits
        step = float(args.vel_step)
        changed = True
        if act == "VX_UP":
            cmd[0] = min(vx_max, cmd[0] + step)
        elif act == "VX_DOWN":
            cmd[0] = max(vx_min, cmd[0] - step)
        elif act == "VY_LEFT":
            cmd[1] = min(vy_max, cmd[1] + step)
        elif act == "VY_RIGHT":
            cmd[1] = max(vy_min, cmd[1] - step)
        elif act == "YAW_LEFT":
            cmd[2] = min(vyaw_max, cmd[2] + step)
        elif act == "YAW_RIGHT":
            cmd[2] = max(vyaw_min, cmd[2] - step)
        elif act == "CMD_ZERO":
            cmd[:] = 0.0
        else:
            changed = False

        if changed:
            joy_driving = False
            if core.state == PolicyCoreBinding.STATE_STANDBY and act != "CMD_ZERO":
                core.toggle_running()
                print("[ctrl] Auto-switched STANDBY -> RUNNING on velocity input.", flush=True)
            clamp_and_apply_cmd()
            print(f"[cmd] vx={cmd[0]:+.2f}, vy={cmd[1]:+.2f}, vyaw={cmd[2]:+.2f}", flush=True)

    try:
        while not quit_requested:
            sim_t = float(data.time)
            if args.duration > 0.0 and sim_t >= args.duration:
                break
            if viewer is not None and not viewer.is_running():
                break

            # Collect terminal keys
            tkey = term.read_key()
            if tkey is not None:
                act = map_terminal_key_to_action(tkey)
                if act is not None:
                    with action_lock:
                        pending_actions.append(act)

            # Collect Linux gamepad events
            if gamepad and gamepad.active:
                rising_btns = gamepad.poll()
                if 6 in rising_btns:  # BACK
                    with action_lock:
                        pending_actions.append("RELAX")
                if 7 in rising_btns:  # START
                    with action_lock:
                        pending_actions.append("RESPAWN")
                if 2 in rising_btns:  # X
                    with action_lock:
                        pending_actions.append("RESET_SMOOTH")
                if 3 in rising_btns:  # Y
                    with action_lock:
                        pending_actions.append("RESPAWN")
                if 0 in rising_btns:  # A
                    with action_lock:
                        pending_actions.append("TOGGLE_RUN")
                if core.state == PolicyCoreBinding.STATE_RUNNING:
                    moving, gvx, gvy, gvyaw = gamepad.stick_velocity(*core.cmd_limits)
                    if moving:
                        cmd[:] = [gvx, gvy, gvyaw]
                        clamp_and_apply_cmd()
                        joy_driving = True
                    elif joy_driving:
                        cmd[:] = 0.0
                        clamp_and_apply_cmd()
                        joy_driving = False

            # Process queued actions from 3D viewer / terminal / gamepad
            while True:
                with action_lock:
                    if not pending_actions:
                        break
                    act = pending_actions.popleft()
                handle_action(act, float(data.time))
                if quit_requested:
                    break

            if quit_requested:
                break

            # 1) 50 Hz RL step inside the exact C++ PolicyCore
            q, dq, quat_wxyz, ang_vel, lin_acc, base_pos, base_vel_world = read_sim_state(data, mj_joint_names, sim_sensors)
            core.set_sensor(q, dq, quat_wxyz, ang_vel)

            tripped, tilt_rad = core.check_tilt()
            max_tilt_seen = max(max_tilt_seen, tilt_rad)
            min_base_z = min(min_base_z, float(base_pos[2]))

            if tripped and motor_active and not args.no_tilt_protect:
                tilt_tripped = True
                print(
                    f"[SAFETY] Tilt protection tripped at t={sim_t:.2f}s "
                    f"(tilt={math.degrees(tilt_rad):.1f} deg, base_z={base_pos[2]:.3f}m)! "
                    "Switching to damping (press B to respawn upright).",
                    flush=True,
                )
                core.reset_to_idle()
                motor_active = False
                damping_only = True
                if args.headless:
                    break

            res = core.step(sim_t, onnx_infer)
            if not res["ok"]:
                print(f"[ERROR] PolicyCore returned non-finite target at t={sim_t:.2f}s!", flush=True)
                motor_active = False
                damping_only = True
                if args.headless:
                    break
            elif res["has_target"] and res["target"] is not None:
                target_pos = res["target"]

            if res["reset_completed"]:
                print(f"[state] Reset complete at t={sim_t:.2f}s -> STANDBY", flush=True)
                if args.auto_run:
                    core.toggle_running()
                    clamp_and_apply_cmd()
                    print(
                        f"[auto-run] Entering RUNNING at t={sim_t:.2f}s with cmd=({cmd[0]:.2f}, {cmd[1]:.2f}, {cmd[2]:.2f})",
                        flush=True,
                    )

            if core.state == PolicyCoreBinding.STATE_RUNNING:
                vel_samples.append((float(base_vel_world[0]), float(base_vel_world[1]), float(ang_vel[2])))

            # 2) 500 Hz software MIT PD inner loop (emulates on-motor firmware PD in MuJoCo)
            tau = np.zeros(core.num_actions, dtype=np.float64)
            step_peak_tau = 0.0
            for _ in range(pd_per_rl):
                q, dq, quat_wxyz, ang_vel, lin_acc, base_pos, base_vel_world = read_sim_state(data, mj_joint_names, sim_sensors)
                if motor_active and not damping_only:
                    kp_scale = 1.0
                    if kp_ramp_start is not None:
                        kp_scale = max(0.0, min(1.0, (float(data.time) - kp_ramp_start) / kp_ramp_dur))
                    tau = (core.kp * kp_scale) * (np.clip(target_pos, -3.14, 3.14) - q) - core.kd * dq
                else:
                    tau = -core.protect_kd * dq
                if args.effort_limit > 0.0:
                    tau = np.clip(tau, -args.effort_limit, args.effort_limit)
                peak = float(np.max(np.abs(tau)))
                step_peak_tau = max(step_peak_tau, peak)
                max_torque_seen = max(max_torque_seen, peak)
                write_sim_torques(data, act_ids, tau)
                for _ in range(substeps_per_pd):
                    mujoco.mj_step(model, data)

            push_to_web_monitor(
                web_monitor,
                q,
                dq,
                tau,
                quat_wxyz,
                ang_vel,
                lin_acc,
                target_pos if res["has_target"] else None,
                core.state_name,
                motor_active and not damping_only,
                cmd,
            )

            if viewer is not None:
                if not args.no_track_camera:
                    viewer.cam.lookat[0] = float(base_pos[0])
                    viewer.cam.lookat[1] = float(base_pos[1])
                if rl_steps % 5 == 0:
                    update_viewer_hud(
                        viewer, core.state_name, cmd, base_pos, base_vel_world, ang_vel, tilt_rad, step_peak_tau
                    )
                viewer.sync()

            rl_steps += 1
            if realtime:
                target_wall = wall_start + float(data.time)
                remaining = target_wall - time.monotonic()
                if remaining > 0.0:
                    time.sleep(remaining)
    finally:
        term.restore()
        if gamepad is not None:
            gamepad.close()
        if viewer_ctx is not None:
            viewer_ctx.__exit__(None, None, None)
        if web_monitor is not None:
            web_monitor.close()
        core.close()

    wall_elapsed = time.monotonic() - wall_start
    final_z = float(data.body("base_link").xpos[2])
    print("=== Sim2Sim Summary ===", flush=True)
    print(
        f"  sim_time={data.time:.2f}s (wall={wall_elapsed:.2f}s, {rl_steps} RL steps) | "
        f"tilt_tripped={tilt_tripped}",
        flush=True,
    )
    print(
        f"  base_z: final={final_z:.3f}m, min={min_base_z:.3f}m | "
        f"max_tilt={math.degrees(max_tilt_seen):.1f} deg | max_|tau|={max_torque_seen:.2f} Nm",
        flush=True,
    )
    if vel_samples:
        arr = np.asarray(vel_samples)
        tail = arr[len(arr) // 2 :]
        print(
            f"  RUNNING avg vel (2nd half): vx={tail[:,0].mean():.3f} m/s (cmd {cmd[0]:.2f}), "
            f"vy={tail[:,1].mean():.3f} m/s (cmd {cmd[1]:.2f}), "
            f"vyaw={tail[:,2].mean():.3f} rad/s (cmd {cmd[2]:.2f})",
            flush=True,
        )
    return 1 if tilt_tripped else 0


if __name__ == "__main__":
    raise SystemExit(main())
