#!/usr/bin/env python3
# Copyright (c) 2026 Jintao Zhang
# Author: Jintao Zhang
# SPDX-License-Identifier: LicenseRef-MITNC-1.1
# Rights-Reserved: TDM reserved under EU 2019/790 Art. 4(3), subject to LICENSE

"""No-ROS PyQt5 console for HighTorque model control.

Ported from the original zjt_pi_new console_node.py layout:
  - 12-joint table (q_des / q_act / dq_des / dq_act / tau_des / tau_act)
  - IMU rows (roll/pitch/yaw and angular velocity)
  - joystick view
  - realtime robot view
  - CSV data browser tab

ROS subscriptions are replaced by UDP JSON telemetry:
  telemetry: 19870 (node/sim -> console)
  commands:  19871 (console -> node/sim)

The console ON/OFF button is a local key gate only. While ON, keys
9/0/p/i/s/w/t send enable/disable/reset/ik/sin/walk/stand to the node or sim.
While OFF, console keys have no effect. It does not itself enable the robot.
"""

import argparse
import csv
import fcntl
import json
import math
import os
from pathlib import Path
import socket
import sys
import time

import numpy as np

from PyQt5.QtCore import QPointF, Qt, QTimer, pyqtSignal
from PyQt5.QtGui import (
    QBrush, QColor, QFont, QLinearGradient, QPainter, QPen,
    QPolygonF, QRadialGradient,
)
from PyQt5.QtWidgets import (
    QApplication, QFileDialog, QHBoxLayout, QHeaderView, QLabel,
    QListWidget, QListWidgetItem, QMainWindow, QPushButton, QTableWidget,
    QTableWidgetItem, QTabWidget, QVBoxLayout, QWidget,
)

from matplotlib.backends.backend_qt5agg import FigureCanvasQTAgg as FigureCanvas
from matplotlib.figure import Figure


PROJECT_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_CONFIG = PROJECT_ROOT / "apps" / "model_control" / "config" / "pi_model_control.json"
CONSOLE_LOCK = PROJECT_ROOT / "build" / "zjt_pi_console.lock"

IMU_ROWS = ["IMU roll", "IMU pitch", "IMU yaw"]


def quat_to_rpy(w, x, y, z):
    roll = math.atan2(2.0 * (w * x + y * z),
                      1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y),
                     1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def float_list(value, count):
    if not isinstance(value, (list, tuple)) or len(value) < count:
        return None
    try:
        values = [float(value[i]) for i in range(count)]
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    return values


def load_config(path):
    cfg = json.loads(Path(path).read_text(encoding="utf-8"))
    names = cfg["joint_names"]
    if not isinstance(names, list) or len(names) != 12 or len(set(names)) != 12:
        raise ValueError("Expected 12 unique joint names")
    return cfg


def acquire_console_lock():
    """Single-instance lock: returns the open file handle, or None if busy."""
    CONSOLE_LOCK.parent.mkdir(parents=True, exist_ok=True)
    handle = open(CONSOLE_LOCK, "a+")
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        handle.close()
        return None
    handle.seek(0)
    handle.truncate()
    handle.write("%d\n" % os.getpid())
    handle.flush()
    return handle


class UdpConsoleModel:
    """UDP telemetry model exposed to the Qt UI (only touched by the Qt thread)."""

    def __init__(self, joint_names, bind_host, udp_port, cmd_host, cmd_port):
        self.joint_names = list(joint_names)
        self.actual = {}
        self.target = {}
        self.imu = None
        self.joy_axes = [0.0] * 8
        self.controller_state = ""
        self.output_enabled = False
        self.target_is_dry = None
        self.cmd_vel = None
        self.data_stamp = 0.0
        self.state_stamp = 0.0
        self.joy_stamp = 0.0
        self.bind_host = bind_host
        self.udp_port = udp_port
        self.cmd_addr = (cmd_host, cmd_port)
        self.recv_sock = None
        self.send_sock = None

    def open(self):
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.bind((self.bind_host, self.udp_port))
            sock.setblocking(False)
            self.recv_sock = sock
            self.udp_port = sock.getsockname()[1]
        except OSError as exc:
            raise SystemExit(f"Cannot bind telemetry UDP {self.bind_host}:{self.udp_port}: {exc}")
        try:
            self.send_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.send_sock.setblocking(False)
        except OSError as exc:
            print(f"[WARN] cannot create command UDP socket: {exc}")
        print(f"[console] telemetry <- {self.bind_host}:{self.udp_port}")
        print(f"[console] commands -> {self.cmd_addr[0]}:{self.cmd_addr[1]}")

    def poll_telemetry(self):
        if self.recv_sock is None:
            return
        for _ in range(256):
            try:
                data, _ = self.recv_sock.recvfrom(65535)
            except BlockingIOError:
                break
            except OSError:
                break
            try:
                payload = json.loads(data.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            if isinstance(payload, dict):
                self.apply(payload)

    def apply(self, payload):
        msg_type = payload.get("type")
        now = time.monotonic()
        n = len(self.joint_names)

        if msg_type == "state":
            q = float_list(payload.get("q"), n)
            if q is None:
                return
            dq = float_list(payload.get("dq"), n) or [float("nan")] * n
            tau = float_list(payload.get("tau"), n) or [float("nan")] * n
            self.actual = {
                name: (q[i], dq[i], tau[i])
                for i, name in enumerate(self.joint_names)
            }
            self.data_stamp = now
            return

        if msg_type in ("target", "dry_target"):
            q = float_list(payload.get("q"), n)
            if q is None:
                return
            dq = float_list(payload.get("dq"), n) or [float("nan")] * n
            tau = float_list(payload.get("tau"), n) or [float("nan")] * n
            self.target = {
                name: (q[i], dq[i], tau[i])
                for i, name in enumerate(self.joint_names)
            }
            self.target_is_dry = (msg_type == "dry_target")
            state = str(payload.get("state") or "")
            if state:
                self.controller_state = state
                self.state_stamp = now
            self.data_stamp = now
            return

        if msg_type == "enable":
            enabled = payload.get("enabled")
            if isinstance(enabled, bool):
                self.output_enabled = enabled
            state = str(payload.get("state") or "")
            if state:
                self.controller_state = state
                self.state_stamp = now
            cmd_vel = float_list(payload.get("cmd_vel"), 3)
            if cmd_vel is not None:
                self.cmd_vel = cmd_vel
            self.data_stamp = now
            return

        if msg_type == "imu":
            quat = float_list(payload.get("quat"), 4)
            gyro = float_list(payload.get("gyro"), 3) or [0.0, 0.0, 0.0]
            accel = float_list(payload.get("accel"), 3) or [0.0, 0.0, 0.0]
            if quat is not None:
                roll, pitch, yaw = quat_to_rpy(*quat)
                self.imu = {
                    "roll": roll, "pitch": pitch, "yaw": yaw,
                    "wx": gyro[0], "wy": gyro[1], "wz": gyro[2],
                    "ax": accel[0], "ay": accel[1], "az": accel[2],
                }
            self.data_stamp = now
            return

        if msg_type == "joy":
            raw = payload.get("axes")
            if isinstance(raw, (list, tuple)):
                values = []
                for v in raw[:8]:
                    try:
                        values.append(float(v))
                    except (TypeError, ValueError):
                        values.append(0.0)
                while len(values) < 8:
                    values.append(0.0)
                self.joy_axes = values
                self.joy_stamp = now
                self.data_stamp = now

    def send_command(self, command):
        if self.send_sock is None:
            return
        try:
            self.send_sock.sendto(command.encode("ascii"), self.cmd_addr)
            return True
        except OSError:
            return False

    def close(self):
        for sock in (self.recv_sock, self.send_sock):
            if sock is not None:
                try:
                    sock.close()
                except OSError:
                    pass
        self.recv_sock = None
        self.send_sock = None


class JoystickView(QWidget):
    """俯视卡通手柄：半透明点表示左右摇杆位置。"""

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(220)
        self.axes = [0.0] * 8

    def set_axes(self, axes):
        self.axes = list(axes)
        self.update()

    def _axis(self, i):
        return self.axes[i] if i < len(self.axes) else 0.0

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        bg = QLinearGradient(0, 0, 0, self.height())
        bg.setColorAt(0.0, QColor(244, 249, 252))
        bg.setColorAt(1.0, QColor(218, 233, 241))
        p.fillRect(self.rect(), QBrush(bg))

        w, h = self.width(), self.height()
        body_w = min(560, w - 48)
        body_h = min(174, h - 22)
        bx = 24
        by = (h - body_h) / 2

        # 白色描边的手柄外壳
        p.setPen(QPen(QColor(255, 255, 255, 210), 2))
        grad = QLinearGradient(bx, by, bx, by + body_h)
        grad.setColorAt(0.0, QColor(255, 255, 255))
        grad.setColorAt(1.0, QColor(216, 229, 237))
        p.setBrush(QBrush(grad))
        p.drawRoundedRect(int(bx), int(by), int(body_w), int(body_h), 32, 32)

        # 左右握把
        grip_w = body_w * 0.24
        grip_h = body_h * 1.10
        for gx in (bx + body_w * 0.05, bx + body_w * 0.95 - grip_w):
            p.setPen(QPen(QColor(255, 255, 255, 210), 2))
            p.setBrush(QColor(232, 241, 246))
            p.drawRoundedRect(int(gx), int(by - body_h * 0.05),
                              int(grip_w), int(grip_h), int(grip_w / 2),
                              int(grip_w / 2))

        r = min(42, body_h * 0.28)
        left = (bx + body_w * 0.28, by + body_h * 0.52)
        right = (bx + body_w * 0.72, by + body_h * 0.52)

        for cx, cy, label in ((left[0], left[1], "L"), (right[0], right[1], "R")):
            stick = QRadialGradient(cx, cy, r)
            stick.setColorAt(0.0, QColor(252, 254, 255))
            stick.setColorAt(1.0, QColor(202, 219, 229))
            p.setPen(QPen(QColor(255, 255, 255, 220), 2))
            p.setBrush(QBrush(stick))
            p.drawEllipse(int(cx - r), int(cy - r), int(2 * r), int(2 * r))

            p.setPen(QPen(QColor(255, 255, 255, 220), 2))
            p.setBrush(QColor(238, 246, 250))
            p.drawEllipse(int(cx - r * 0.62), int(cy - r * 0.62),
                          int(r * 1.24), int(r * 1.24))

            p.setPen(QColor(78, 101, 120))
            p.setFont(QFont("Sans", 10, QFont.Bold))
            p.drawText(int(cx - 30), int(cy + r + 19), "%s" % label)

        def dot(cx, cy, ax, ay):
            dx = max(-1.0, min(1.0, self._axis(ax)))
            dy = max(-1.0, min(1.0, self._axis(ay)))
            # 界面约定：x 反向，y 正常
            px = cx - dx * r * 0.72
            py = cy - dy * r * 0.72
            p.setPen(Qt.NoPen)
            p.setBrush(QColor(90, 225, 255, 165))
            p.drawEllipse(int(px - 8), int(py - 8), 16, 16)
            p.setBrush(QColor(220, 250, 255, 210))
            p.drawEllipse(int(px - 3), int(py - 3), 6, 6)

        dot(left[0], left[1], 0, 1)
        dot(right[0], right[1], 3, 4)

        # 中间功能键
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(170, 192, 204))
        for ox in (-18, 18):
            p.drawRoundedRect(int(bx + body_w * 0.5 + ox - 7),
                              int(by + body_h * 0.66), 14, 8, 4, 4)

        # 数值
        p.setPen(QColor(62, 82, 102))
        p.setFont(QFont("Monospace", 9))
        p.drawText(int(left[0] - 38), int(by + body_h + 20),
                   "L % .2f, % .2f" % (-self._axis(0), self._axis(1)))
        p.drawText(int(right[0] - 38), int(by + body_h + 20),
                   "R % .2f, % .2f" % (-self._axis(3), self._axis(4)))
        p.end()


class RobotView(QWidget):
    """固定相机的轻量 3D 框架：QPainter 正交投影 + 方块/连杆。"""

    def __init__(self):
        super().__init__()
        self.setMinimumHeight(230)
        self.joints = {}
        self.imu = None

    def set_data(self, joints, imu):
        self.joints = joints
        self.imu = imu
        self.update()

    @staticmethod
    def _vadd(a, b):
        return (a[0] + b[0], a[1] + b[1], a[2] + b[2])

    @staticmethod
    def _vsub(a, b):
        return (a[0] - b[0], a[1] - b[1], a[2] - b[2])

    @staticmethod
    def _vmul(a, s):
        return (a[0] * s, a[1] * s, a[2] * s)

    @staticmethod
    def _cross(a, b):
        return (a[1] * b[2] - a[2] * b[1],
                a[2] * b[0] - a[0] * b[2],
                a[0] * b[1] - a[1] * b[0])

    @staticmethod
    def _norm(a):
        n = math.sqrt(sum(v * v for v in a)) + 1e-12
        return (a[0] / n, a[1] / n, a[2] / n)

    @staticmethod
    def _rx(a):
        c, s = math.cos(a), math.sin(a)
        return ((1, 0, 0), (0, c, -s), (0, s, c))

    @staticmethod
    def _ry(a):
        c, s = math.cos(a), math.sin(a)
        return ((c, 0, s), (0, 1, 0), (-s, 0, c))

    @staticmethod
    def _rz(a):
        c, s = math.cos(a), math.sin(a)
        return ((c, -s, 0), (s, c, 0), (0, 0, 1))

    @staticmethod
    def _mm(a, b):
        return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(3))
                           for j in range(3)) for i in range(3))

    @staticmethod
    def _mv(r, v):
        return (sum(r[0][i] * v[i] for i in range(3)),
                sum(r[1][i] * v[i] for i in range(3)),
                sum(r[2][i] * v[i] for i in range(3)))

    def _q(self, name):
        item = self.joints.get(name, self.joints.get(name.removesuffix("_joint")))
        if not item:
            return 0.0
        value = item[0]
        return value if math.isfinite(value) else 0.0

    def _project(self, v):
        # 固定相机：先绕 z 转，再俯视
        cy, sy = math.cos(math.radians(-18)), math.sin(math.radians(-18))
        cp, sp = math.cos(math.radians(16)), math.sin(math.radians(16))
        x1 = cy * v[0] - sy * v[1]
        y1 = sy * v[0] + cy * v[1]
        z1 = v[2]
        y2 = cp * y1 - sp * z1
        z2 = sp * y1 + cp * z1
        scale = min(self.width(), self.height()) * 0.85
        return (self.width() * 0.5 + x1 * scale,
                self.height() * 0.36 - z2 * scale)

    def _box(self, painter, p, r, size, color):
        sx, sy, sz = size
        local = [(-sx/2, -sy/2, -sz/2), (sx/2, -sy/2, -sz/2),
                 (sx/2, sy/2, -sz/2), (-sx/2, sy/2, -sz/2),
                 (-sx/2, -sy/2, sz/2), (sx/2, -sy/2, sz/2),
                 (sx/2, sy/2, sz/2), (-sx/2, sy/2, sz/2)]
        pts = [self._vadd(p, self._mv(r, q)) for q in local]
        faces = [(0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4),
                 (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
        self._polys(painter, pts, faces, color)

    def _link(self, painter, a, b, width, color):
        d = self._norm(self._vsub(b, a))
        ref = (0, 0, 1) if abs(d[2]) < 0.9 else (1, 0, 0)
        u = self._norm(self._cross(d, ref))
        v = self._norm(self._cross(d, u))
        h = width / 2
        pts = [
            self._vadd(a, self._vadd(self._vmul(u, h), self._vmul(v, h))),
            self._vadd(a, self._vadd(self._vmul(u, -h), self._vmul(v, h))),
            self._vadd(a, self._vadd(self._vmul(u, -h), self._vmul(v, -h))),
            self._vadd(a, self._vadd(self._vmul(u, h), self._vmul(v, -h))),
            self._vadd(b, self._vadd(self._vmul(u, h), self._vmul(v, h))),
            self._vadd(b, self._vadd(self._vmul(u, -h), self._vmul(v, h))),
            self._vadd(b, self._vadd(self._vmul(u, -h), self._vmul(v, -h))),
            self._vadd(b, self._vadd(self._vmul(u, h), self._vmul(v, -h))),
        ]
        faces = [(0, 1, 2, 3), (4, 5, 6, 7), (0, 1, 5, 4),
                 (1, 2, 6, 5), (2, 3, 7, 6), (3, 0, 4, 7)]
        self._polys(painter, pts, faces, color)

    def _polys(self, painter, pts, faces, color):
        for face in faces:
            poly = QPolygonF([QPointF(*self._project(pts[i])) for i in face])
            painter.setBrush(QColor(*color))
            painter.setPen(Qt.NoPen)
            painter.drawPolygon(poly)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        bg = QLinearGradient(0, 0, 0, self.height())
        bg.setColorAt(0.0, QColor(244, 249, 252))
        bg.setColorAt(1.0, QColor(218, 233, 241))
        p.fillRect(self.rect(), QBrush(bg))

        # 地面只画一个色块，不画网格线
        floor = QPolygonF([
            QPointF(*self._project((-0.45, -0.45, -0.5))),
            QPointF(*self._project((0.45, -0.45, -0.5))),
            QPointF(*self._project((0.45, 0.45, -0.5))),
            QPointF(*self._project((-0.45, 0.45, -0.5))),
        ])
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(196, 214, 225))
        p.drawPolygon(floor)

        imu = self.imu or {}
        rpy = (imu.get("roll", 0.0), imu.get("pitch", 0.0), imu.get("yaw", 0.0))
        rb = self._mm(self._mm(self._rz(rpy[2]), self._ry(rpy[1])),
                      self._rx(rpy[0]))

        # 两条腿：先算几何，再按 足 -> 小腿 -> 大腿 -> 上身 分层绘制
        L1, L2, foot = 0.18, 0.18, 0.035
        legs = []
        for side, sign in (("l", 1.0), ("r", -1.0)):
            hip = self._mv(rb, (0.0, sign * 0.16, 0.0))
            hip_pitch = self._q("%s_hip_pitch_joint" % side)
            hip_roll = self._q("%s_hip_roll_joint" % side)
            hip_yaw = self._q("%s_thigh_joint" % side)
            knee = self._q("%s_calf_joint" % side)
            ankle_pitch = self._q("%s_ankle_pitch_joint" % side)
            ankle_roll = self._q("%s_ankle_roll_joint" % side)

            rleg = self._mm(rb, self._mm(self._rz(hip_yaw),
                             self._mm(self._ry(hip_pitch), self._rx(hip_roll))))
            knee_pos = self._vadd(hip, self._mv(rleg, (0.0, 0.0, -L1)))
            rknee = self._mm(rleg, self._ry(knee))
            ankle_pos = self._vadd(knee_pos, self._mv(rknee, (0.0, 0.0, -L2)))
            rankle = self._mm(rknee, self._mm(self._ry(ankle_pitch),
                                               self._rx(ankle_roll)))
            foot_pos = self._vadd(ankle_pos, self._mv(rankle, (0.0, 0.0, -foot)))
            legs.append((hip, knee_pos, ankle_pos, rankle, foot_pos))

        left_leg, right_leg = legs

        def draw_leg(leg, thigh_color, calf_color, ankle_color):
            hip, knee_pos, ankle_pos, rankle, foot_pos = leg
            self._box(p, foot_pos, rankle, (0.11, 0.06, 0.035), (230, 180, 80))
            self._link(p, ankle_pos, foot_pos, 0.032, ankle_color)
            self._link(p, knee_pos, ankle_pos, 0.04, calf_color)
            self._link(p, hip, knee_pos, 0.045, thigh_color)

        draw_leg(left_leg, (70, 165, 220), (75, 185, 230), (90, 200, 240))
        self._box(p, (0.0, 0.0, 0.0), rb, (0.18, 0.14, 0.22), (110, 160, 210))
        draw_leg(right_leg, (60, 200, 140), (70, 220, 170), (80, 205, 160))

        p.end()


class RangeRuler(QWidget):
    """曲线图下方的双端横轴范围标尺。"""

    rangeChanged = pyqtSignal(float, float)

    def __init__(self):
        super().__init__()
        self.minimum = 0.0
        self.maximum = 1.0
        self.low = 0.0
        self.high = 1.0
        self._drag = None
        self.setMinimumHeight(58)
        self.setMaximumHeight(58)
        self.setEnabled(False)
        self.setMouseTracking(True)
        self.setToolTip("拖动两端调整横轴显示范围")

    def set_range(self, low, high):
        if high <= low:
            high = low + 1.0
        self.blockSignals(True)
        self.minimum = float(low)
        self.maximum = float(high)
        self.low = self.minimum
        self.high = self.maximum
        self.blockSignals(False)
        self.update()

    def _track_bounds(self):
        return 16, max(self.width() - 16, 17)

    def _to_x(self, value):
        left, right = self._track_bounds()
        if self.maximum <= self.minimum:
            return float(left)
        t = (value - self.minimum) / (self.maximum - self.minimum)
        return left + t * (right - left)

    def _to_value(self, x):
        left, right = self._track_bounds()
        t = (x - left) / float(max(right - left, 1))
        t = max(0.0, min(1.0, t))
        return self.minimum + t * (self.maximum - self.minimum)

    def _handle_positions(self):
        return self._to_x(self.low), self._to_x(self.high)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        p.fillRect(self.rect(), QColor("#ffffff"))

        left, right = self._track_bounds()
        y = self.height() // 2 - 2

        p.setPen(QPen(QColor("#c5d0da"), 1))
        for i in range(11):
            x = int(left + i * (right - left) / 10.0)
            p.drawLine(x, y - 4, x, y + 4)
        p.setPen(QPen(QColor("#aebccb"), 2))
        p.drawLine(int(left), y, int(right), y)

        low_x, high_x = self._handle_positions()
        p.setPen(QPen(QColor("#3b82c4"), 4))
        p.drawLine(int(low_x), y, int(high_x), y)

        p.setFont(QFont("Sans", 8))
        for value, x in ((self.low, low_x), (self.high, high_x)):
            p.setPen(QPen(QColor("#2f6fa8"), 2))
            p.setBrush(QBrush(QColor("#ffffff")))
            p.drawEllipse(int(x) - 6, y - 6, 12, 12)
            p.setPen(QPen(QColor("#2f4f6f")))
            label = "%d" % round(value)
            p.drawText(int(x) - 24, y + 10, 48, 16, Qt.AlignCenter, label)

    def mousePressEvent(self, event):
        if not self.isEnabled() or event.button() != Qt.LeftButton:
            return
        x = event.x()
        low_x, high_x = self._handle_positions()
        if abs(x - low_x) <= abs(x - high_x):
            self._drag = "low"
        else:
            self._drag = "high"
        if min(abs(x - low_x), abs(x - high_x)) > 14:
            self._drag = None

    def mouseMoveEvent(self, event):
        if self._drag is None:
            return
        value = self._to_value(event.x())
        if self._drag == "low":
            self.low = min(max(value, self.minimum), self.high)
        else:
            self.high = max(min(value, self.maximum), self.low)
        self.update()
        self.rangeChanged.emit(self.low, self.high)

    def mouseReleaseEvent(self, event):
        self._drag = None


class DataPage(QWidget):
    """CSV 数据浏览：左侧勾选变量，右侧显示时域曲线。"""

    def __init__(self):
        super().__init__()
        self.header = []
        self.data = None

        layout = QVBoxLayout(self)
        layout.setContentsMargins(10, 8, 10, 8)
        layout.setSpacing(6)

        top = QHBoxLayout()
        self.open_btn = QPushButton("选择 CSV 数据文件")
        self.open_btn.clicked.connect(self.open_file)
        top.addWidget(self.open_btn)
        self.file_label = QLabel("未选择文件")
        self.file_label.setStyleSheet("color: #4f657a;")
        top.addWidget(self.file_label)
        top.addStretch(1)
        layout.addLayout(top)

        body = QHBoxLayout()
        self.variable_list = QListWidget()
        self.variable_list.setMinimumWidth(260)
        self.variable_list.setMaximumWidth(380)
        self.variable_list.itemChanged.connect(self.update_plot)
        body.addWidget(self.variable_list, 0)

        self.figure = Figure(figsize=(7, 5), dpi=100)
        self.canvas = FigureCanvas(self.figure)
        self.axes = self.figure.add_subplot(111)
        self.axes.set_xlabel("Sample")
        self.axes.set_ylabel("Value")
        self.axes.grid(True, alpha=0.25)
        self.axes.set_title("Select variables on the left")

        plot_layout = QVBoxLayout()
        plot_layout.setContentsMargins(0, 0, 0, 0)
        plot_layout.setSpacing(4)
        plot_layout.addWidget(self.canvas, 1)
        self.range_ruler = RangeRuler()
        self.range_ruler.rangeChanged.connect(self.on_range_changed)
        plot_layout.addWidget(self.range_ruler)
        body.addLayout(plot_layout, 1)
        layout.addLayout(body, 1)

    def ordered_columns(self, header):
        """把列按 torso / 关节 / 足端的顺序重排，返回原始列索引。"""
        available = set(header)
        order = []
        used = set()

        def add(name):
            if name in available and name not in used:
                order.append(header.index(name))
                used.add(name)

        torso_components = {
            "pos": ["x", "y", "z", "roll", "pitch", "yaw"],
            "vel": ["vx", "vy", "vz", "wx", "wy", "wz"],
            "acc": ["ax", "ay", "az", "alpha_x", "alpha_y", "alpha_z"],
        }
        for field in ("pos", "vel", "acc"):
            for prefix in ("actual", "target"):
                for comp in torso_components[field]:
                    add(prefix + "_torso_" + field + "_" + comp)

        joints = [
            "r_hip_pitch", "r_hip_roll", "r_thigh",
            "r_calf", "r_ankle_pitch", "r_ankle_roll",
            "l_hip_pitch", "l_hip_roll", "l_thigh",
            "l_calf", "l_ankle_pitch", "l_ankle_roll",
        ]
        for joint in joints:
            for field in ("pos", "vel", "acc", "tau"):
                for prefix in ("actual", "target"):
                    add(prefix + "_" + joint + "_" + field)

        for side in ("r", "l"):
            for field in ("pos", "vel"):
                for prefix in ("actual", "target"):
                    for axis in ("x", "y", "z"):
                        add(prefix + "_" + side + "_foot_" + field + "_" + axis)
            for axis in ("x", "y", "z"):
                add("actual_" + side + "_foot_force_" + axis)

        for name in ("actual_r_foot_contact", "actual_l_foot_contact",
                     "contact_state"):
            add(name)
        for name in header:
            add(name)
        return order

    def open_file(self):
        start_dir = str(PROJECT_ROOT / "data_log")
        if not os.path.isdir(start_dir):
            start_dir = str(PROJECT_ROOT)
        path, _ = QFileDialog.getOpenFileName(
            self, "选择 CSV 数据文件", start_dir,
            "CSV files (*.csv);;All files (*)")
        if not path:
            return

        try:
            with open(path, "r", newline="") as f:
                rows = list(csv.reader(f))
            if not rows:
                raise ValueError("CSV 文件为空")
            header = [name.strip() for name in rows[0]]
            data_rows = []
            for row in rows[1:]:
                if not row or not any(cell.strip() for cell in row):
                    continue
                values = []
                for i in range(len(header)):
                    cell = row[i].strip() if i < len(row) else ""
                    values.append(float(cell) if cell else float("nan"))
                data_rows.append(values)
            if not data_rows:
                raise ValueError("CSV 文件没有数据行")
            data = np.asarray(data_rows, dtype=float)
        except Exception as exc:  # noqa: BLE001
            self.file_label.setText("读取失败：%s" % exc)
            self.file_label.setStyleSheet("color: #b03a2e;")
            return

        order = self.ordered_columns(header)
        self.header = [header[i] for i in order]
        self.data = data[:, order]
        self.file_label.setText("%s    行=%d  列=%d" % (
            os.path.basename(path), data.shape[0], data.shape[1]))
        self.file_label.setStyleSheet("color: #4f657a;")
        self.variable_list.blockSignals(True)
        self.variable_list.clear()
        for name in self.header:
            item = QListWidgetItem(name)
            item.setFlags(item.flags() | Qt.ItemIsUserCheckable)
            item.setCheckState(Qt.Unchecked)
            self.variable_list.addItem(item)
        self.variable_list.blockSignals(False)
        self.range_ruler.set_range(0.0, float(max(self.data.shape[0] - 1, 1)))
        self.range_ruler.setEnabled(True)
        self.update_plot()

    def on_range_changed(self, low, high):
        if self.data is None:
            return
        self.axes.set_xlim(low, high)
        self.canvas.draw_idle()

    def update_plot(self, *_args):
        self.axes.clear()
        self.axes.set_xlabel("Sample")
        self.axes.set_ylabel("Value")
        self.axes.grid(True, alpha=0.25)
        if self.data is None:
            self.axes.set_title("Select variables on the left")
            self.canvas.draw_idle()
            return

        selected = []
        for row in range(self.variable_list.count()):
            item = self.variable_list.item(row)
            if item.checkState() == Qt.Checked and row < self.data.shape[1]:
                selected.append(row)

        if not selected:
            self.axes.set_title("Select variables on the left")
            self.canvas.draw_idle()
            return

        x = np.arange(self.data.shape[0])
        for col in selected:
            self.axes.plot(x, self.data[:, col], linewidth=1.0, label=self.header[col])
        self.axes.set_title("Time Domain")
        if len(selected) > 1:
            self.axes.legend(fontsize=8, loc="best")
        self.axes.set_xlim(self.range_ruler.low, self.range_ruler.high)
        self.figure.tight_layout()
        self.canvas.draw_idle()


class ConsoleWindow(QMainWindow):
    def __init__(self, model):
        super().__init__()
        self.model = model
        self.enabled = False
        self.last_command = "—"
        self.rows = []

        self.setWindowTitle("zjt_pi 控制台")
        self.setStyleSheet("QMainWindow { background: #edf4f8; }")
        self.resize(1100, 820)
        self.setFocusPolicy(Qt.StrongFocus)

        root = QWidget()
        self.setCentralWidget(root)
        root_layout = QVBoxLayout(root)
        root_layout.setContentsMargins(0, 0, 0, 0)
        root_layout.setSpacing(0)

        self.tabs = QTabWidget()
        self.tabs.currentChanged.connect(self._tab_changed)
        root_layout.addWidget(self.tabs)

        control_page = QWidget()
        layout = QVBoxLayout(control_page)
        layout.setContentsMargins(8, 6, 8, 6)
        layout.setSpacing(4)

        top = QHBoxLayout()
        self.control_btn = QPushButton("控制：OFF")
        self.control_btn.setCheckable(True)
        self.control_btn.setFocusPolicy(Qt.NoFocus)
        self.control_btn.setMinimumSize(220, 58)
        self.control_btn.setFont(QFont("Sans", 13, QFont.Bold))
        self.control_btn.setStyleSheet("""
            QPushButton {
                background: #253243; color: #dbe7f5;
                border: 1px solid #49627d; border-radius: 14px;
                padding: 10px 22px;
            }
            QPushButton:hover { background: #304156; }
            QPushButton:checked {
                background: #1d7f68; color: #ffffff;
                border: 1px solid #39c9a2;
            }
        """)
        self.control_btn.toggled.connect(self.on_control_toggled)
        top.addWidget(self.control_btn)

        title = QLabel("ZJT_PI  CONTROL")
        title.setFont(QFont("Sans", 14, QFont.Bold))
        title.setStyleSheet("color: #233f57; padding-left: 12px;")
        top.addWidget(title)

        self.status_label = QLabel("状态：—    输出：OFF")
        self.status_label.setFont(QFont("Monospace", 10))
        self.status_label.setStyleSheet("color: #355671; padding-left: 18px;")
        top.addWidget(self.status_label)
        top.addStretch(1)
        layout.addLayout(top)

        self.table = QTableWidget(0, 7)
        self.table.setHorizontalHeaderLabels([
            "关节 / 量", "q_des[°]", "q_act[°]", "dq_des[°/s]",
            "dq_act[°/s]", "tau_des[Nm]", "tau_act[Nm]",
        ])
        self.table.setEditTriggers(QTableWidget.NoEditTriggers)
        self.table.setSelectionMode(QTableWidget.NoSelection)
        self.table.setFocusPolicy(Qt.NoFocus)
        self.table.horizontalHeader().setStretchLastSection(True)
        self.table.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        self.table.setFont(QFont("Monospace", 9))
        self.table.verticalHeader().setDefaultSectionSize(24)
        self.table.setMinimumHeight(395)
        self.table.setMaximumHeight(410)
        self.table.setColumnWidth(0, 200)
        header = self.table.horizontalHeader()
        header.setSectionResizeMode(0, QHeaderView.Interactive)
        for col in range(1, 7):
            header.setSectionResizeMode(col, QHeaderView.Stretch)
        content = QWidget()
        content_layout = QVBoxLayout(content)
        content_layout.setContentsMargins(0, 0, 0, 0)
        content_layout.addWidget(self.table, 0)

        bottom = QHBoxLayout()
        self.joy_view = JoystickView()
        self.joy_view.setFixedSize(600, 230)
        bottom.addWidget(self.joy_view, 0)

        self.robot_view = RobotView()
        self.robot_view.setFixedWidth(300)
        self.robot_view.setMinimumHeight(230)
        bottom.addWidget(self.robot_view, 0)
        content_layout.addLayout(bottom, 0)

        content.setFixedSize(900, 660)
        wrapper = QHBoxLayout()
        wrapper.addStretch(1)
        wrapper.addWidget(content)
        wrapper.addStretch(1)
        layout.addLayout(wrapper, 0)

        hint = QLabel("单位：角度 deg | 角速度 deg/s | 力矩 Nm    "
                      "控制 ON 后按键：9=使能 0=空跑 p=reset i=ik s=sin w=walk t=WBC x=速度清零 Space=停止")
        hint.setFont(QFont("Sans", 9))
        layout.addWidget(hint)

        self.tabs.addTab(control_page, "控制")
        self.data_page = DataPage()
        self.tabs.addTab(self.data_page, "数据")

        self.sync_rows()
        self.update_view()
        self.setFocus()

    def _tab_changed(self, index):
        if index == 0:
            self.setFocus()

    def on_control_toggled(self, checked):
        self.enabled = bool(checked)
        self.control_btn.setText("控制：ON" if self.enabled else "控制：OFF")
        self._set_status_text()
        self.setFocus()

    def publish(self, command):
        self.last_command = command if self.model.send_command(command) else "发送失败"
        self._set_status_text()

    def keyPressEvent(self, event):
        if not self.enabled or self.tabs.currentIndex() != 0:
            return super().keyPressEvent(event)
        if event.isAutoRepeat():
            event.accept()
            return
        key = event.text().lower()
        commands = {
            "9": "enable", "0": "disable",
            "p": "reset", "i": "ik", "s": "sin", "w": "walk", "t": "stand",
            "x": "vel 0 0 0", " ": "stop",
        }
        if key in commands:
            self.publish(commands[key])
            event.accept()
            return
        super().keyPressEvent(event)

    def sync_rows(self):
        names = list(IMU_ROWS) + list(self.model.joint_names)
        if names == self.rows:
            return
        self.rows = names
        self.table.setRowCount(len(names))
        for i, name in enumerate(names):
            self.table.setItem(i, 0, QTableWidgetItem(name))

    @staticmethod
    def deg(value):
        if value is None or not math.isfinite(value):
            return None
        return math.degrees(value)

    @staticmethod
    def fmt(value, scale=1.0):
        if value is None or not math.isfinite(value):
            return "--"
        return "% .4f" % (value * scale)

    @staticmethod
    def set_item(table, row, col, text):
        item = table.item(row, col)
        if item is None:
            item = QTableWidgetItem()
            table.setItem(row, col, item)
        item.setText(text)
        item.setTextAlignment(int(Qt.AlignRight | Qt.AlignVCenter))

    def _set_status_text(self):
        state = self.model.controller_state or "—"
        output = "ON" if self.model.output_enabled else "OFF"
        age = "—"
        if self.model.data_stamp > 0.0:
            age_ms = (time.monotonic() - self.model.data_stamp) * 1000.0
            age = ("%d ms" % age_ms) if age_ms < 500.0 else "过期"
        self.status_label.setText(
            "状态：%s    输出：%s    数据：%s    命令：%s" % (
                state, output, age, self.last_command))

    def update_view(self):
        self.sync_rows()
        imu = self.model.imu
        actual = self.model.actual
        target = self.model.target
        for i, name in enumerate(self.rows):
            if name in actual or name in target:
                a = actual.get(name, (None, None, None))
                t = target.get(name, (None, None, None))
                values = (self.deg(t[0]), self.deg(a[0]),
                          self.deg(t[1]), self.deg(a[1]), t[2], a[2])
            elif name.startswith("IMU"):
                if imu is None:
                    values = (None, None, None, None, None, None)
                else:
                    field = name.split()[-1].lower()
                    q = math.degrees(imu[field])
                    dq = math.degrees({"roll": imu["wx"], "pitch": imu["wy"],
                                       "yaw": imu["wz"]}[field])
                    values = (None, q, None, dq, None, None)
            else:
                values = (None,) * 6
            for col, value in enumerate(values, start=1):
                self.set_item(self.table, i, col, self.fmt(value))

        self.joy_view.set_axes(self.model.joy_axes if time.monotonic() - self.model.joy_stamp < 0.5 else [0.0] * 8)
        self.robot_view.set_data(actual, imu)
        self._set_status_text()


def build_arg_parser():
    parser = argparse.ArgumentParser(description="zjt_pi no-ROS PyQt5 console")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--bind", default="127.0.0.1", help="UDP telemetry bind address")
    parser.add_argument("--udp-port", type=int, default=0,
                        help="UDP telemetry listen port (default: config monitor_port or 19870)")
    parser.add_argument("--cmd-port", type=int, default=0,
                        help="UDP command send port (default: config cmd_port or 19871)")
    parser.add_argument("--node-host", default="127.0.0.1", help="Node/sim command host")
    parser.add_argument("--duration", type=float, default=0.0,
                        help="Close automatically after N seconds (0=interactive)")
    return parser


def main():
    args = build_arg_parser().parse_args()
    cfg = load_config(args.config)

    names = cfg["joint_names"]
    runtime = cfg["runtime"]
    udp_port = args.udp_port or int(runtime["monitor_port"])
    cmd_port = args.cmd_port or int(runtime["cmd_port"])

    lock_handle = acquire_console_lock()
    if lock_handle is None:
        print("[console] another console is already running.")
        return 0

    try:
        app = QApplication(sys.argv)
        model = UdpConsoleModel(names, args.bind, udp_port,
                                args.node_host, cmd_port)
        model.open()
        window = ConsoleWindow(model)
        window.show()
        if not app.platformName().startswith("wayland"):
            window.raise_()
            window.activateWindow()

        def report_window():
            if window.windowHandle().isExposed():
                print(f"[console] Window visible ({app.platformName()})", flush=True)
            else:
                print("[console] Window not exposed. Check the desktop or minimized windows.", flush=True)

        QTimer.singleShot(1000, report_window)

        recv_timer = QTimer()
        recv_timer.timeout.connect(model.poll_telemetry)
        recv_timer.start(20)

        view_timer = QTimer()
        view_timer.timeout.connect(window.update_view)
        view_timer.start(50)

        if args.duration > 0.0:
            QTimer.singleShot(int(args.duration * 1000.0), app.quit)

        try:
            app.exec_()
        finally:
            recv_timer.stop()
            view_timer.stop()
            model.close()
    finally:
        lock_handle.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
