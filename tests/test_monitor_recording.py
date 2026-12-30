"""Offline unit tests for HighTorque read-only web joint monitor and CSV recorder."""
import csv
import io
import json
import math
from pathlib import Path
import queue
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import patch
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from apps.monitor.csv_recorder import CsvRecorder
from apps.monitor.joint_monitor import DEFAULT_JOINT_NAMES, JointMonitor, load_config_defaults, read_ros_imu


def make_sample(number=1):
    return dict(
        sample_id=number,
        simulation_time=number / 50.0,
        age_ms=0.0,
        output_enabled=False,
        dry_run=True,
        controller_state="RUNNING",
        cmd_vel=[0.2, 0.0, -0.1],
        imu_meta=dict(topic="/imu/data", age_ms=5.0, fresh=True, valid=True, samples=number),
        imu=dict(
            rpy=[0.1, 0.2, 0.3],
            gyroscope=[0.01, 0.02, 0.03],
            accelerometer=[0.0, 0.0, 9.81],
            quaternion=[1.0, 0.0, 0.0, 0.0],
            projected_gravity=[0.0, 0.0, -1.0],
        ),
        joints=[
            dict(
                index=i,
                name=name,
                enabled=False,
                active=False,
                target_available=(i == 0),
                q=-0.123456,
                dq=0.5,
                tau=1.5 if i == 0 else None,
                q_target=0.25,
                dq_target=0.0,
                error=0.373456,
                kp=[50, 40, 30, 50, 40, 20, 50, 40, 30, 50, 40, 20][i],
                kd=1.0,
            )
            for i, name in enumerate(DEFAULT_JOINT_NAMES)
        ],
    )


def make_ros_imu(w=1.0, x=0.0, y=0.0, z=0.0, gx=0.0, gy=0.0, gz=0.0, ax=0.0, ay=0.0, az=9.81):
    return SimpleNamespace(
        orientation=SimpleNamespace(x=x, y=y, z=z, w=w),
        angular_velocity=SimpleNamespace(x=gx, y=gy, z=gz),
        linear_acceleration=SimpleNamespace(x=ax, y=ay, z=az),
    )


def make_joint_state(positions, velocities=None, efforts=None, frame_id=""):
    return SimpleNamespace(
        header=SimpleNamespace(frame_id=frame_id),
        position=list(positions),
        velocity=list(velocities) if velocities is not None else [],
        effort=list(efforts) if efforts is not None else [],
    )


class ImuParsingTests(unittest.TestCase):
    def test_identity_and_rotations(self):
        imu = read_ros_imu(make_ros_imu())
        self.assertIsNotNone(imu)
        for got, exp in zip(imu["projected_gravity"], [0.0, 0.0, -1.0]):
            self.assertAlmostEqual(got, exp, places=6)
        for got, exp in zip(imu["rpy"], [0.0, 0.0, 0.0]):
            self.assertAlmostEqual(got, exp, places=6)

        # +90 deg pitch nose-down: body +X points down (world -Z) -> projected_gravity = [+1, 0, 0]
        s = math.sqrt(0.5)
        pitched = read_ros_imu(make_ros_imu(w=s, x=0.0, y=s, z=0.0))
        for got, exp in zip(pitched["projected_gravity"], [1.0, 0.0, 0.0]):
            self.assertAlmostEqual(got, exp, places=6)
        self.assertAlmostEqual(pitched["rpy"][1], math.pi / 2.0, places=6)

        # +90 deg roll right-side-down: body +Y points up (world +Z) -> projected_gravity = [0, -1, 0]
        rolled = read_ros_imu(make_ros_imu(w=s, x=s, y=0.0, z=0.0))
        for got, exp in zip(rolled["projected_gravity"], [0.0, -1.0, 0.0]):
            self.assertAlmostEqual(got, exp, places=6)
        self.assertAlmostEqual(rolled["rpy"][0], math.pi / 2.0, places=6)

    def test_invalid_quaternion_returns_none_orientation(self):
        imu = read_ros_imu(make_ros_imu(w=0.0, x=0.0, y=0.0, z=0.0))
        self.assertIsNone(imu["quaternion"])
        self.assertIsNone(imu["rpy"])
        self.assertIsNone(imu["projected_gravity"])
        self.assertEqual(imu["gyroscope"], [0.0, 0.0, 0.0])


class DryRunAndTargetPrecedenceTests(unittest.TestCase):
    def test_dry_run_vs_real_target_precedence(self):
        with tempfile.TemporaryDirectory() as directory:
            monitor = JointMonitor(
                "127.0.0.1",
                0,
                rate_hz=1000.0,
                record_dir=directory,
                kp=[50, 40, 30, 50, 40, 20, 50, 40, 30, 50, 40, 20],
                kd=[1.0] * 12,
            )
            try:
                # Dry-run: enable=0, dry_run_target published, no real target
                monitor.on_enable(make_joint_state([0.0] * 12, velocities=[0.3, 0.0, 0.1], frame_id="RUNNING"))
                monitor.on_dry_target(make_joint_state([0.4] * 12, frame_id="RUNNING"))
                monitor.on_imu(make_ros_imu())
                monitor.on_state(make_joint_state([0.1] * 12, velocities=[0.2] * 12))
                with monitor.lock:
                    snap = monitor.snapshot_locked()
                self.assertTrue(snap["dry_run"])
                self.assertFalse(snap["output_enabled"])
                self.assertEqual(snap["controller_state"], "RUNNING")
                self.assertEqual(snap["cmd_vel"], [0.3, 0.0, 0.1])
                self.assertTrue(snap["joints"][0]["target_available"])
                self.assertAlmostEqual(snap["joints"][0]["q_target"], 0.4)
                self.assertAlmostEqual(snap["joints"][0]["error"], 0.3)
                self.assertFalse(snap["joints"][0]["active"])
                self.assertIsNone(snap["joints"][0]["tau"])
                self.assertEqual(snap["joints"][0]["kp"], 50.0)
                self.assertEqual(snap["joints"][5]["kp"], 20.0)
                self.assertEqual(snap["joints"][5]["kd"], 1.0)

                # Switch to real output: enable=1, real target published -> dry_run must be False, active True
                monitor.next_capture = 0.0
                monitor.on_enable(make_joint_state([1.0] * 12, velocities=[0.0, 0.0, 0.0], frame_id="STANDBY"))
                monitor.on_target(make_joint_state([-0.2] * 12, frame_id="STANDBY"))
                monitor.on_state(make_joint_state([0.0] * 12, velocities=[0.0] * 12, efforts=[1.25] * 12))
                with monitor.lock:
                    snap = monitor.snapshot_locked()
                self.assertFalse(snap["dry_run"])
                self.assertTrue(snap["output_enabled"])
                self.assertEqual(snap["controller_state"], "STANDBY")
                self.assertAlmostEqual(snap["joints"][0]["q_target"], -0.2)
                self.assertTrue(snap["joints"][0]["active"])
                self.assertAlmostEqual(snap["joints"][0]["tau"], 1.25)

                # Verify zero-ROS UDP JSON packet ingestion
                monitor.next_capture = 0.0
                monitor.on_udp_packet({"type": "enable", "enabled": False, "state": "RUNNING", "cmd_vel": [0.2, -0.1, 0.05]})
                monitor.on_udp_packet({"type": "dry_target", "state": "RUNNING", "q": [0.35] * 12})
                monitor.on_udp_packet({"type": "imu", "quat": [1.0, 0.0, 0.0, 0.0], "gyro": [0.01, 0.02, 0.03], "accel": [0.0, 0.0, 9.81]})
                monitor.on_udp_packet({"type": "state", "q": [0.05] * 12, "dq": [0.1] * 12, "tau": [0.5] * 12})
                with monitor.lock:
                    snap = monitor.snapshot_locked()
                self.assertTrue(snap["dry_run"])
                self.assertFalse(snap["output_enabled"])
                self.assertEqual(snap["controller_state"], "RUNNING")
                self.assertEqual(snap["cmd_vel"], [0.2, -0.1, 0.05])
                self.assertAlmostEqual(snap["joints"][0]["q"], 0.05)
                self.assertAlmostEqual(snap["joints"][0]["q_target"], 0.35)
                self.assertAlmostEqual(snap["joints"][0]["tau"], 0.5)
            finally:
                monitor.close()


class RecorderTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.recorder = CsvRecorder(self.temp.name, DEFAULT_JOINT_NAMES)

    def tearDown(self):
        self.recorder.stop()
        self.temp.cleanup()

    def test_complete_rows_survive_stop_and_new_recorder(self):
        recorder = self.recorder
        recorder.start()
        with self.assertRaises(ValueError):
            recorder.start()
        for number in range(1, 21):
            recorder.submit(make_sample(number))
        recorder.stop()
        state = recorder.status()
        self.assertEqual(state["rows"], 20)
        self.assertFalse(state["saving"])
        self.assertEqual(state["lost_samples"], 0)
        path = recorder.download_path(state["filename"])
        with path.open(encoding="utf-8-sig", newline="") as handle:
            rows = list(csv.DictReader(handle))
        self.assertEqual(len(rows), 20)
        self.assertEqual(rows[-1]["sample_id"], "20")
        self.assertEqual(rows[0]["controller_state"], "RUNNING")
        self.assertEqual(rows[0]["dry_run"], "1")
        self.assertEqual(rows[0]["output_enabled"], "0")
        self.assertEqual(rows[0]["joint_0_l_hip_pitch_q_rad"], "-0.123456")
        self.assertEqual(rows[0]["joint_0_l_hip_pitch_q_target_rad"], "0.25")
        self.assertEqual(rows[0]["joint_0_l_hip_pitch_kp"], "50")
        self.assertEqual(rows[0]["joint_0_l_hip_pitch_kd"], "1.0")
        self.assertEqual(rows[0]["joint_5_l_ankle_roll_kp"], "20")
        self.assertEqual(rows[0]["joint_0_l_hip_pitch_tau_Nm"], "1.5")
        self.assertEqual(rows[0]["joint_1_l_hip_roll_q_target_rad"], "")
        self.assertEqual(rows[0]["joint_1_l_hip_roll_tau_Nm"], "")
        self.assertEqual(rows[0]["imu_projected_gravity_z"], "-1.0")
        self.assertIsNone(rows[0].get(None))

        fresh = CsvRecorder(self.temp.name, DEFAULT_JOINT_NAMES)
        self.assertEqual(fresh.status()["files"][0]["name"], path.name)
        self.assertEqual(fresh.download_path(path.name), path)

    def test_queue_overflow_stops_and_reports_missing_sample(self):
        entered, release = threading.Event(), threading.Event()
        original = self.recorder._row

        def blocked_row(*args):
            entered.set()
            if not release.wait(5):
                raise OSError("test timed out")
            return original(*args)

        self.recorder._row = blocked_row
        self.recorder.start()
        self.recorder.submit(make_sample(1))
        self.assertTrue(entered.wait(2))
        try:
            with self.recorder.lock:
                self.recorder.pending = queue.Queue(maxsize=1)
            self.recorder.submit(make_sample(2))
            self.recorder.submit(make_sample(3))
            self.assertFalse(self.recorder.status()["recording"])
        finally:
            release.set()
        self.recorder.stop()
        state = self.recorder.status()
        self.assertEqual(state["rows"], 2)
        self.assertEqual(state["lost_samples"], 1)
        self.assertIn("队列溢出", state["error"])

    def test_start_refuses_low_disk_space(self):
        with patch(
            "apps.monitor.csv_recorder.shutil.disk_usage",
            return_value=SimpleNamespace(free=10 * 1024 * 1024),
        ):
            with self.assertRaises(OSError):
                self.recorder.start()
        self.assertFalse(self.recorder.status()["recording"])
        self.assertEqual(self.recorder.status()["files"], [])

    def test_download_rejects_paths_and_invalid_names(self):
        for name in ("../secret.csv", "/tmp/a.csv", "hightorque-monitor-\r\n.csv", "bad.csv"):
            with self.assertRaises(FileNotFoundError):
                self.recorder.download_path(name)


class HttpRecordingTests(unittest.TestCase):
    def test_http_endpoints_and_recording_without_browser(self):
        with tempfile.TemporaryDirectory() as directory:
            monitor = JointMonitor("127.0.0.1", 0, record_dir=directory)
            monitor.start()
            base = "http://127.0.0.1:" + str(monitor.server.server_port)

            def request(path, method="GET", origin=None):
                headers = {"Content-Type": "application/json"}
                if origin:
                    headers["Origin"] = origin
                return urlopen(
                    Request(
                        base + path,
                        data=b"{}" if method == "POST" else None,
                        method=method,
                        headers=headers,
                    ),
                    timeout=5,
                )

            try:
                with urlopen(base + "/", timeout=5) as response:
                    html = response.read().decode("utf-8")
                    self.assertIn("HighTorque", html)

                with request("/api/recordings/start", "POST") as response:
                    name = json.load(response)["filename"]

                with self.assertRaises(HTTPError) as error:
                    request("/api/recordings/download?name=" + name)
                self.assertEqual(error.exception.code, 409)
                error.exception.close()

                monitor.on_enable(make_joint_state([0.0] * 12, velocities=[0.1, 0.0, 0.0], frame_id="RUNNING"))
                monitor.on_dry_target(make_joint_state([0.25] * 12, frame_id="RUNNING"))
                monitor.on_imu(make_ros_imu())
                monitor.on_state(make_joint_state([0.1] * 12, velocities=[0.2] * 12, efforts=[0.5] * 12))

                with request("/api/joints") as response:
                    snap = json.load(response)
                    self.assertTrue(snap["dry_run"])
                    self.assertEqual(snap["controller_state"], "RUNNING")

                with request("/api/recordings") as response:
                    self.assertTrue(json.load(response)["recording"])

                with request("/api/recordings/stop", "POST") as response:
                    state = json.load(response)
                self.assertEqual(state["rows"], 1)
                self.assertFalse(state["saving"])

                with request("/api/recordings/download?name=" + name) as response:
                    rows = list(csv.DictReader(io.StringIO(response.read().decode("utf-8-sig"))))
                    self.assertIn(name, response.headers["Content-Disposition"])
                self.assertEqual(len(rows), 1)
                self.assertEqual(rows[0]["joint_11_r_ankle_roll_q_rad"], "0.1")
                self.assertEqual(rows[0]["joint_11_r_ankle_roll_q_target_rad"], "0.25")
                self.assertEqual(rows[0]["joint_11_r_ankle_roll_tau_Nm"], "0.5")

                with self.assertRaises(HTTPError) as error:
                    request("/api/recordings/start", "POST", "https://other.example")
                self.assertEqual(error.exception.code, 403)
                error.exception.close()
            finally:
                monitor.close()


if __name__ == "__main__":
    unittest.main()
