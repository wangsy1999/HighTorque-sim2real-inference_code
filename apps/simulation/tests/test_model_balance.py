"""Closed-loop MuJoCo regression. Run with the simulation venv after building the C API."""
import json
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import run_model_sim as sim


class ModelBalance(unittest.TestCase):
    def check_balance(self, mode, vx=0.0):
        cfg = json.loads(sim.DEFAULT_CONFIG.read_text())
        urdf = (sim.DEFAULT_CONFIG.parent / cfg["urdf_path"]).resolve()
        limits = sim.rbt_to_zjt(np.array(cfg["torque_limit"]))
        hz = int(cfg["control_frequency"])
        self.assertEqual(1000 % hz, 0)
        self.assertFalse(cfg["low_level_pd_enable"])
        mit = sim.MitServo(limits) if cfg.get("mit_joint_pd") else None
        bus_steps = 1000 // int(cfg["pd_ctrl_freq"])
        plant = sim.ZjtMuJoCoPlant(sim.DEFAULT_XML, 1000)
        plant.reset(np.zeros(12))
        core = sim.ModelControlCore(sim.DEFAULT_LIB, 1 / hz, str(urdf))
        self.addCleanup(core.close)
        desired = np.zeros(15)
        min_z, peak_tilt = np.inf, 0.0
        for i in range(30 * hz):
            t = i / hz
            q, dq, tau, quat, gyro, accel = plant.read()
            rpy = sim.quat_to_rpy(quat)
            z = plant.data.qpos[2]
            tilt = max(abs(rpy[0]), abs(rpy[1]))
            self.assertTrue(z > 0.25 and tilt < 0.7, f"{t=}, {z=}, {rpy=}")
            min_z, peak_tilt = min(min_z, z), max(peak_tilt, tilt)
            if t >= 1.2:
                desired[0] = vx
            rc, tq, tdq, cmd = core.step(q, dq, tau, *rpy, gyro, accel,
                                      sim.MODE_RESET if t < 1.2 else mode, desired)
            self.assertTrue(rc == 0 and np.isfinite(cmd).all(), f"{t=}")
            if mit:
                gains = core.mit()
                self.assertTrue(all(np.isfinite(a).all() for a in gains))
                if t < 1.2:
                    self.assertTrue(np.all(gains[2] == 0))
                    self.assertTrue(np.all(gains[0] > 0))
            else:
                plant.set_torque(np.clip(cmd, -limits, limits))
            for j in range(1000 // hz):
                if mit:
                    q = plant.data.qpos[plant.qpos_adr]
                    dq = plant.data.qvel[plant.dof_adr]
                    if j % bus_steps == 0:
                        mit.latch(t + j / 1000, q, dq, tq, tdq, gains)
                    plant.set_torque(mit.torque(q, dq))
                plant.step()
        x, y = plant.data.qpos[:2]
        print(f"{mode=} {vx=} {min_z=:.3f} {peak_tilt=:.3f} {x=:.3f} {y=:.3f}")
        if vx:
            self.assertGreater(x * np.sign(vx), 0.5 * abs(vx) * (30 - 1.2))

    def test_reset_with_delayed_command(self):
        cfg = json.loads(sim.DEFAULT_CONFIG.read_text())
        urdf = (sim.DEFAULT_CONFIG.parent / cfg["urdf_path"]).resolve()
        core = sim.ModelControlCore(sim.DEFAULT_LIB, 0.004, str(urdf))
        self.addCleanup(core.close)
        plant = sim.ZjtMuJoCoPlant(sim.DEFAULT_XML, 1000)
        plant.reset(np.zeros(12))
        servo = sim.MitServo(sim.rbt_to_zjt(np.array(cfg["torque_limit"])))
        pending = [None] * 4  # 4 ms delay after the bus latches a frame
        settled = []
        for i in range(4000):
            q, dq, tau, quat, gyro, accel = plant.read()
            if i % 4 == 0:
                rc, tq, tdq, _ = core.step(q, dq, tau, *sim.quat_to_rpy(quat), gyro, accel,
                                            sim.MODE_RESET, np.zeros(15))
                self.assertEqual(rc, 0)
                gains = core.mit()
            if i % 2 == 0:
                servo.latch(i / 1000, q, dq, tq, tdq, gains)
            pending.append(servo.frame)
            frame = pending.pop(0)
            if frame is not None:
                current = servo.frame
                servo.frame = frame
                plant.set_torque(servo.torque(q, dq))
                servo.frame = current
            plant.step()
            self.assertGreater(plant.data.qpos[2], 0.25)
            if i >= 3000:
                settled.append(q)
        self.assertLess(np.max(np.ptp(settled, axis=0)), 0.001)

    def test_mit_modes(self):
        cfg = json.loads(sim.DEFAULT_CONFIG.read_text())
        urdf = (sim.DEFAULT_CONFIG.parent / cfg["urdf_path"]).resolve()
        core = sim.ModelControlCore(sim.DEFAULT_LIB, 1 / cfg["control_frequency"], str(urdf))
        self.addCleanup(core.close)
        q = np.tile([-0.45, 0., 0., 0.90, -0.45, 0.], 2)
        zeros = np.zeros(12)
        for name in ("wait", "reset", "walk", "stand", "ik", "sin", "reset"):
            for i in range(450 if name == "stand" else 10):
                rc, tq, tdq, total = core.step(q, zeros, zeros, 0., 0., 0., zeros[:3],
                                               [0., 0., 9.81], sim.MODE_MAP[name], np.zeros(15))
                self.assertEqual(rc, 0)
                kp, kd, ff = core.mit()
                if name in ("reset", "wait", "ik", "sin"):
                    np.testing.assert_array_equal(ff, np.zeros(12))
                    np.testing.assert_allclose(kp * (tq - q) + kd * tdq, total, atol=1e-10)
                if name == "stand" and i == 0:
                    self.assertEqual(kp[0], 60.)
            if name == "stand":
                np.testing.assert_allclose(kp, 0.3)
            if name == "walk":
                self.assertEqual(sorted([kp[0], kp[6]]), [1., 45.])
                np.testing.assert_array_equal(ff[kp > 1], 0.)

    def test_stand(self):
        self.check_balance(sim.MODE_STAND)

    def test_march(self):
        self.check_balance(sim.MODE_WALK)

    def test_forward(self):
        self.check_balance(sim.MODE_WALK, 0.15)


if __name__ == "__main__":
    unittest.main()
