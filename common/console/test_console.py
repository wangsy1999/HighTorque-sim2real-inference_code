"""Offscreen integration test using a private loopback MuJoCo session."""
import json
import os
from pathlib import Path
import socket
import subprocess
import tempfile
import time
import unittest

os.environ["QT_QPA_PLATFORM"] = "offscreen"
from PyQt5.QtTest import QTest
from zjt_pi_console import (QApplication, Qt, ConsoleWindow, UdpConsoleModel,
                            DEFAULT_CONFIG, PROJECT_ROOT, load_config)


class ConsoleTest(unittest.TestCase):
    def test_simulator(self):
        app = QApplication.instance() or QApplication([])
        cfg = load_config(DEFAULT_CONFIG)
        host = "127.0.0.1"
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as receiver:
            receiver.bind((host, 0))
            port = receiver.getsockname()[1]
            model = UdpConsoleModel(cfg["joint_names"], host, 0, host, port)
            model.open()
            self.addCleanup(model.close)
            window = ConsoleWindow(model)
            self.addCleanup(window.close)
            window.show()
            app.processEvents()
            QTest.keyClick(window, Qt.Key_P)
            receiver.settimeout(0.05)
            with self.assertRaises(socket.timeout):
                receiver.recv(64)
            model.apply({"type": "state", "q": list(range(12))})
            window.update_view()
            self.assertEqual(window.robot_view._q("l_calf_joint"), 3)
            self.assertEqual(window.robot_view._q("r_calf_joint"), 9)
            cfg["runtime"].update(monitor_host=host, monitor_port=model.recv_sock.getsockname()[1],
                                  cmd_port=port)
        cfg["urdf_path"] = str((DEFAULT_CONFIG.parent / cfg["urdf_path"]).resolve())
        sim = PROJECT_ROOT / "apps/simulation"
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "test.json"
            path.write_text(json.dumps(cfg))
            proc = subprocess.Popen([sim / ".venv/bin/python", sim / "run_model_sim.py",
                                     "--headless", "--config", path, "--duration", "120"])
            try:
                def wait_mode(state):
                    deadline = time.monotonic() + 8
                    while time.monotonic() < deadline:
                        model.poll_telemetry()
                        if model.controller_state == state:
                            window.update_view()
                            return
                        app.processEvents()
                        time.sleep(0.005)
                    self.fail(f"Expected {state}, received {model.controller_state}")

                wait_mode("DRYRUN_WAIT")
                window.control_btn.click()
                for key, state in [(Qt.Key_P, "ACTIVE_RESET"), (Qt.Key_W, "ACTIVE_WALK"),
                                   (Qt.Key_T, "ACTIVE_STAND"), (Qt.Key_0, "DRYRUN_STAND")]:
                    QTest.keyClick(window, key)
                    wait_mode(state)
                self.assertIsNotNone(model.imu)
                self.assertEqual(window.table.rowCount(), 15)
                for col in range(1, 7):
                    self.assertNotEqual(window.table.item(3, col).text(), "--")
                QTest.keyClick(window, Qt.Key_Space)
                self.assertEqual(proc.wait(timeout=4), 0)
            finally:
                if proc.poll() is None:
                    proc.terminate()
                    proc.wait(timeout=4)


if __name__ == "__main__":
    unittest.main()
