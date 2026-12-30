#!/usr/bin/env python3
"""Standalone read-only UDP telemetry subscriber and local web joint monitor for HighTorque robots.

Inspired by wangsy1999/g1_deploy/apps/monitor/joint_monitor.py.
Zero ROS dependencies: listens for JSON datagrams over loopback UDP and never sends motion commands.
"""
import argparse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import shutil
import socket
import threading
import time
from urllib.parse import parse_qs, urlsplit

if __package__:
    from .csv_recorder import CsvRecorder
else:
    from csv_recorder import CsvRecorder

DEFAULT_CONFIG_PATH = Path(__file__).resolve().parent.parent / "locomotion" / "config" / "pi_locomotion.json"


def _parse_vec3(values):
    if not isinstance(values, (list, tuple)) or len(values) < 3:
        return None
    try:
        out = [float(values[0]), float(values[1]), float(values[2])]
        return out if all(math.isfinite(v) for v in out) else None
    except (TypeError, ValueError):
        return None


def parse_imu(quat=None, gyro=None, accel=None):
    """Convert raw [w,x,y,z] quaternion, gyro, accel into normalized IMU snapshot dict."""
    quaternion = None
    rpy = None
    projected_gravity = None
    if isinstance(quat, (list, tuple)) and len(quat) >= 4:
        try:
            q_vals = [float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])]
            if all(math.isfinite(v) for v in q_vals):
                norm_sq = sum(v * v for v in q_vals)
                if norm_sq > 1e-12:
                    norm = math.sqrt(norm_sq)
                    w, x, y, z = [v / norm for v in q_vals]
                    quaternion = [w, x, y, z]
                    rpy = [
                        math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y)),
                        math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x)))),
                        math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)),
                    ]
                    projected_gravity = [
                        2.0 * (w * y - x * z),
                        -2.0 * (w * x + y * z),
                        2.0 * (x * x + y * y) - 1.0,
                    ]
        except (TypeError, ValueError):
            pass

    gyroscope = _parse_vec3(gyro)
    accelerometer = _parse_vec3(accel)
    if quaternion is None and gyroscope is None and accelerometer is None:
        return None
    return {
        "quaternion": quaternion,
        "rpy": rpy,
        "gyroscope": gyroscope,
        "accelerometer": accelerometer,
        "projected_gravity": projected_gravity,
    }


def _extract_targets(positions, velocities, count):
    if not isinstance(positions, (list, tuple)) or len(positions) < count:
        return None
    velocities = velocities or ()
    targets = []
    for i in range(count):
        q = float(positions[i])
        dq = float(velocities[i]) if i < len(velocities) else 0.0
        if not (math.isfinite(q) and math.isfinite(dq)):
            return None
        targets.append((q, dq))
    return targets


def load_monitor_config(config_path):
    """Strict fail-fast loader for pi_locomotion.json (no silent defaults or YAML fallback)."""
    path = Path(config_path)
    if not path.is_file():
        raise FileNotFoundError(f"Monitor config file not found: {path}")
    data = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError(f"Monitor config must be a JSON object: {path}")

    num_actions = data.get("num_actions")
    joint_names = data.get("joint_names")
    stiffness = data.get("stiffness")
    damping = data.get("damping")
    runtime = data.get("runtime")
    if not isinstance(num_actions, int) or num_actions <= 0:
        raise ValueError(f"Missing or invalid 'num_actions' in {path}")
    if not isinstance(joint_names, list) or len(joint_names) != num_actions:
        raise ValueError(f"'joint_names' must have length {num_actions} in {path}")
    if not isinstance(stiffness, list) or len(stiffness) != num_actions:
        raise ValueError(f"'stiffness' must have length {num_actions} in {path}")
    if not isinstance(damping, list) or len(damping) != num_actions:
        raise ValueError(f"'damping' must have length {num_actions} in {path}")
    if not isinstance(runtime, dict) or not isinstance(runtime.get("monitor_port"), int):
        raise ValueError(f"Missing 'runtime.monitor_port' in {path}")

    return {
        "joint_names": tuple(str(name) for name in joint_names),
        "stiffness": [float(v) for v in stiffness],
        "damping": [float(v) for v in damping],
        "monitor_host": str(runtime.get("monitor_host", "127.0.0.1")),
        "monitor_port": int(runtime["monitor_port"]),
    }


class JointMonitor:
    def __init__(
        self,
        joint_names,
        host="127.0.0.1",
        port=8765,
        rate_hz=50.0,
        record_dir=None,
        kp=None,
        kd=None,
    ):
        if not joint_names:
            raise ValueError("joint_names must be non-empty")
        if not math.isfinite(rate_hz) or rate_hz <= 0:
            raise ValueError("Joint monitor rate must be positive")
        self.period = 1.0 / rate_hz
        self.names = tuple(str(n) for n in joint_names)
        self.kp = self._normalize_gains(kp, len(self.names))
        self.kd = self._normalize_gains(kd, len(self.names))
        self.lock = threading.Lock()
        self.changed = threading.Condition(self.lock)
        self.stopping = threading.Event()

        self.last_capture = None
        self.imu = None
        self.imu_at = None
        self.imu_count = 0

        self.target = None
        self.target_at = None
        self.dry_target = None
        self.dry_target_at = None
        self.enable = None
        self.enable_at = None
        self.controller_state = None
        self.cmd_vel = None
        self.cmd_vel_at = None

        self.started_at = time.monotonic()
        self.next_capture = self.started_at
        self.snapshot = {
            "sample_id": 0,
            "simulation_time": 0.0,
            "joints": [],
            "output_enabled": None,
            "dry_run": False,
            "controller_state": None,
            "cmd_vel": None,
            "imu": None,
        }

        self.html = (Path(__file__).parent / "static" / "joint_monitor.html").read_bytes()
        self.recorder = CsvRecorder(record_dir or Path.home() / "logs", self.names)
        monitor = self

        class Handler(BaseHTTPRequestHandler):
            def do_GET(self):
                path = urlsplit(self.path).path
                if path == "/api/recordings":
                    self.json_response(monitor.recorder.status())
                    return
                if path == "/api/recordings/download":
                    self.download_csv()
                    return
                if path == "/api/stream":
                    self.stream()
                    return
                if path in ("/", "/index.html"):
                    content, mime = monitor.html, "text/html; charset=utf-8"
                elif path == "/api/joints":
                    with monitor.lock:
                        state = monitor.snapshot_locked()
                    content = json.dumps(state, allow_nan=False).encode()
                    mime = "application/json; charset=utf-8"
                else:
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", mime)
                self.send_header("Content-Length", str(len(content)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    self.wfile.write(content)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def json_response(self, state, code=200):
                content = json.dumps(state, allow_nan=False).encode()
                self.send_response(code)
                self.send_header("Content-Type", "application/json; charset=utf-8")
                self.send_header("Content-Length", str(len(content)))
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                try:
                    self.wfile.write(content)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def do_POST(self):
                path = urlsplit(self.path).path
                if path not in ("/api/recordings/start", "/api/recordings/stop"):
                    self.send_error(404)
                    return
                origin = self.headers.get("Origin")
                if (origin and urlsplit(origin).netloc != self.headers.get("Host")) or self.headers.get(
                    "Content-Type", ""
                ).split(";")[0] != "application/json":
                    self.json_response({"error": "仅接受同源 JSON 请求"}, 403)
                    return
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if not 0 <= length <= 1024:
                        raise ValueError("请求过大")
                    body = json.loads(self.rfile.read(length) or b"{}")
                    if not isinstance(body, dict):
                        raise ValueError("请求必须为 JSON 对象")
                    if path.endswith("/start"):
                        monitor.recorder.start()
                    else:
                        monitor.recorder.stop()
                    self.json_response(monitor.recorder.status())
                except ValueError as error:
                    self.json_response({"error": str(error)}, 409)
                except OSError as error:
                    self.json_response({"error": str(error)}, 500)

            def download_csv(self):
                name = parse_qs(urlsplit(self.path).query).get("name", [None])[0]
                try:
                    path = monitor.recorder.download_path(name)
                    with path.open("rb") as handle:
                        self.send_response(200)
                        self.send_header("Content-Type", "text/csv; charset=utf-8")
                        self.send_header("Content-Disposition", f'attachment; filename="{path.name}"')
                        self.send_header("Content-Length", str(path.stat().st_size))
                        self.send_header("Cache-Control", "no-store")
                        self.end_headers()
                        shutil.copyfileobj(handle, self.wfile)
                except FileNotFoundError:
                    self.send_error(404)
                except ValueError as error:
                    self.json_response({"error": str(error)}, 409)
                except (BrokenPipeError, ConnectionResetError):
                    pass

            def log_message(self, *_):
                pass

            def stream(self):
                self.send_response(200)
                self.send_header("Content-Type", "text/event-stream")
                self.send_header("Cache-Control", "no-store")
                self.send_header("X-Accel-Buffering", "no")
                self.end_headers()
                self.connection.settimeout(5)
                previous = -1
                try:
                    while not monitor.stopping.is_set():
                        with monitor.changed:
                            monitor.changed.wait_for(
                                lambda: monitor.stopping.is_set()
                                or monitor.snapshot["sample_id"] != previous,
                                timeout=1,
                            )
                            if monitor.stopping.is_set():
                                break
                            previous = monitor.snapshot["sample_id"]
                            state = monitor.snapshot_locked()
                        content = json.dumps(state, allow_nan=False, separators=(",", ":"))
                        self.wfile.write(("data: " + content + "\n\n").encode())
                        self.wfile.flush()
                except (OSError, TimeoutError):
                    pass

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.thread = threading.Thread(
            target=self.server.serve_forever,
            name="joint-monitor",
            daemon=True,
        )

    @staticmethod
    def _normalize_gains(values, count):
        if not isinstance(values, (list, tuple)) or len(values) != count:
            return tuple(None for _ in range(count))
        result = []
        for value in values:
            try:
                num = float(value)
                result.append(num if math.isfinite(num) else None)
            except (TypeError, ValueError):
                result.append(None)
        return tuple(result)

    def start(self):
        self.thread.start()
        host, port = self.server.server_address[:2]
        print(f"HighTorque joint monitor: http://{host}:{port}", flush=True)

    def snapshot_locked(self):
        now = time.monotonic()
        state = dict(self.snapshot)
        state["age_ms"] = None if self.last_capture is None else round((now - self.last_capture) * 1000.0, 1)
        imu_age = None if self.imu_at is None else (now - self.imu_at) * 1000.0
        imu_fresh = imu_age is not None and imu_age < 500.0 and self.imu is not None
        state["imu"] = self.imu if imu_fresh else None
        state["imu_meta"] = {
            "topic": "udp:imu",
            "age_ms": None if imu_age is None else round(imu_age, 1),
            "fresh": imu_fresh,
            "valid": self.imu is not None,
            "samples": self.imu_count,
        }
        return state

    def on_udp_packet(self, payload):
        """Ingest one JSON telemetry packet emitted by MonitorPublisher."""
        if not isinstance(payload, dict):
            return
        msg_type = payload.get("type")
        if msg_type == "state":
            self.on_state(payload.get("q"), payload.get("dq") or (), payload.get("tau") or ())
        elif msg_type == "target":
            self.on_target(payload.get("q"))
        elif msg_type == "dry_target":
            self.on_dry_target(payload.get("q"))
        elif msg_type == "enable":
            self.on_enable(
                enabled=bool(payload.get("enabled", False)),
                state=str(payload.get("state") or ""),
                cmd_vel=payload.get("cmd_vel"),
            )
        elif msg_type == "imu":
            self.on_imu(quat=payload.get("quat"), gyro=payload.get("gyro"), accel=payload.get("accel"))
        elif msg_type == "cmd_vel":
            vel = _parse_vec3(payload.get("vel"))
            if vel is not None:
                with self.lock:
                    self.cmd_vel = vel
                    self.cmd_vel_at = time.monotonic()

    def on_imu(self, quat=None, gyro=None, accel=None):
        data = parse_imu(quat, gyro, accel)
        with self.changed:
            self.imu = data
            self.imu_at = time.monotonic()
            self.imu_count += 1
            self.changed.notify_all()

    def on_target(self, positions, velocities=()):
        target = _extract_targets(positions, velocities, len(self.names))
        if target is None:
            return
        with self.lock:
            self.target = target
            self.target_at = time.monotonic()

    def on_dry_target(self, positions, velocities=()):
        target = _extract_targets(positions, velocities, len(self.names))
        if target is None:
            return
        with self.lock:
            self.dry_target = target
            self.dry_target_at = time.monotonic()

    def on_enable(self, enabled, state="", cmd_vel=None):
        vel = _parse_vec3(cmd_vel)
        now = time.monotonic()
        with self.lock:
            self.enable = [bool(enabled)] * len(self.names)
            self.enable_at = now
            self.controller_state = state or None
            if vel is not None:
                self.cmd_vel = vel
                self.cmd_vel_at = now

    def on_state(self, positions, velocities=(), efforts=()):
        now = time.monotonic()
        if not isinstance(positions, (list, tuple)) or len(positions) < len(self.names):
            return
        velocities = velocities or ()
        efforts = efforts or ()

        with self.lock:
            if now < self.next_capture:
                return
            target = self.target
            target_fresh = self.target_at is not None and now - self.target_at < 0.5
            enable = self.enable
            enable_fresh = self.enable_at is not None and now - self.enable_at < 0.5
            dry_target = self.dry_target
            dry_run = (
                self.dry_target_at is not None
                and now - self.dry_target_at < 0.5
                and not (enable_fresh and enable[0])
            )
            controller_state = self.controller_state if enable_fresh else None
            cmd_vel = self.cmd_vel if (self.cmd_vel_at is not None and now - self.cmd_vel_at < 1.0) else None
            imu = self.imu if (self.imu_at is not None and now - self.imu_at < 0.5) else None

        joints = []
        for index, name in enumerate(self.names):
            q = float(positions[index])
            dq = float(velocities[index]) if index < len(velocities) else 0.0
            tau = None
            if index < len(efforts):
                raw_tau = float(efforts[index])
                if math.isfinite(raw_tau):
                    tau = raw_tau
            if not (math.isfinite(q) and math.isfinite(dq)):
                return

            desired = dry_target if dry_run else target if target_fresh else None
            q_target, dq_target = desired[index] if desired is not None else (0.0, 0.0)
            target_available = desired is not None
            joints.append(
                {
                    "index": index,
                    "name": name,
                    "q": q,
                    "dq": dq,
                    "tau": tau,
                    "q_target": q_target,
                    "dq_target": dq_target,
                    "error": q_target - q,
                    "kp": self.kp[index],
                    "kd": self.kd[index],
                    "target_available": target_available,
                    "enabled": enable[index] if enable_fresh else None,
                    "active": bool(target_fresh and not dry_run),
                }
            )

        state = {
            "sample_id": self.snapshot["sample_id"] + 1,
            "dry_run": dry_run,
            "simulation_time": now - self.started_at,
            "joints": joints,
            "output_enabled": enable[0] if enable_fresh else None,
            "controller_state": controller_state,
            "cmd_vel": cmd_vel,
            "imu": imu,
        }
        try:
            json.dumps(state, allow_nan=False)
        except ValueError:
            return

        with self.changed:
            self.snapshot = state
            self.last_capture = now
            self.recorder.submit(self.snapshot_locked())
            slots = int((now - self.next_capture) / self.period) + 1
            self.next_capture += slots * self.period
            self.changed.notify_all()

    def close(self):
        self.stopping.set()
        with self.changed:
            self.changed.notify_all()
        if self.thread.is_alive():
            self.server.shutdown()
            self.thread.join(timeout=2)
        self.server.server_close()
        self.recorder.stop()


def main():
    parser = argparse.ArgumentParser(description="HighTorque zero-ROS read-only web joint monitor")
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH, help="Path to pi_locomotion.json")
    parser.add_argument("--udp-host", default=None, help="Override runtime.monitor_host from JSON")
    parser.add_argument("--udp-port", type=int, default=None, help="Override runtime.monitor_port from JSON")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--rate", type=float, default=50.0, help="Sampling limit in Hz (default: 50)")
    parser.add_argument("--record-dir", type=Path, help="CSV directory (default: ~/logs)")
    args = parser.parse_args()

    cfg = load_monitor_config(args.config)
    udp_host = args.udp_host or cfg["monitor_host"]
    udp_port = args.udp_port if args.udp_port is not None else cfg["monitor_port"]

    if not 1 <= args.port <= 65535 or not 1 <= udp_port <= 65535 or not math.isfinite(args.rate) or args.rate <= 0:
        parser.error("rate must be positive; ports must be 1..65535")

    monitor = JointMonitor(
        joint_names=cfg["joint_names"],
        host=args.host,
        port=args.port,
        rate_hz=args.rate,
        record_dir=args.record_dir,
        kp=cfg["stiffness"],
        kd=cfg["damping"],
    )

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind((udp_host, udp_port))
    sock.settimeout(0.2)

    try:
        monitor.start()
        print(
            f"Listening (read-only, 0-ROS) on udp://{udp_host}:{udp_port}. Ctrl+C to exit.",
            flush=True,
        )
        while True:
            try:
                raw, _ = sock.recvfrom(65535)
            except socket.timeout:
                continue
            try:
                payload = json.loads(raw.decode("utf-8"))
            except (UnicodeDecodeError, json.JSONDecodeError):
                continue
            monitor.on_udp_packet(payload)
    except KeyboardInterrupt:
        pass
    finally:
        sock.close()
        monitor.close()


if __name__ == "__main__":
    main()
