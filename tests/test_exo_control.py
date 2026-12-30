"""Comprehensive unit and end-to-end tests for exo_control."""

from __future__ import annotations

import json
import math
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))

from brain_py.calibration import CalibrationData, solve_calibration
from brain_py.config import (
    gravity_torque_shoulder,
    load_config,
    shoulder_angle_to_motor,
    shoulder_torque_to_motor,
)
from brain_py.estimator import FlexionEstimator
from brain_py.imu_driver import SimImuReader, parse_imu_line
from brain_py.intent_fsm import IntentFSM
from brain_py.ipc_client import DaemonIpcClient
from brain_py.mpc_controller import ShoulderQPMPC


class TestExoControl(unittest.TestCase):
    def setUp(self) -> None:
        self.cfg = load_config(ROOT / "config" / "default_config.json")

    def test_biomechanics_and_transmission_match_report(self) -> None:
        # Report Appendix 2: naked arm peak ~9.82 N*m, 1 kg tool peak ~16.19 N*m, 26T pinion drives 54T gear
        tau_1kg = gravity_torque_shoulder(math.radians(90.0), self.cfg, assist_level=1.0)
        self.assertAlmostEqual(tau_1kg, 16.20, delta=0.05)

        cfg_naked = json.loads(json.dumps(self.cfg))
        cfg_naked["biomechanics"]["tool_mass_kg"] = 0.0
        tau_naked = gravity_torque_shoulder(math.radians(90.0), cfg_naked, assist_level=1.0)
        self.assertAlmostEqual(tau_naked, 9.82, delta=0.05)

        tau_motor = shoulder_torque_to_motor(16.19, "exo_coupled", self.cfg)
        self.assertAlmostEqual(tau_motor, -16.19 * 26 / 54, places=6)

    def test_imu_parsers_legacy_and_compact(self) -> None:
        legacy = (
            "DATA,13109,1311447,1,1,0,3,3,68,428,-59,-8700,145,115,-17,"
            "0.0522,-0.0072,-1.0620,2.2656,1.7969,-0.2656,-314,-375,479,-47.1,-56.25,71.85"
        )
        s1 = parse_imu_line(legacy)
        self.assertIsNotNone(s1)
        assert s1 is not None
        self.assertEqual(s1.fmt, "legacy27")
        self.assertAlmostEqual(s1.acc_g[2], -1.0620, places=4)
        self.assertAlmostEqual(s1.gyro_dps[0], 2.2656, places=4)

        compact = "IMU,42,1020,0.01,-0.7071,-0.7071,15.2,-0.1,0.3"
        s2 = parse_imu_line(compact)
        self.assertIsNotNone(s2)
        assert s2 is not None
        self.assertEqual(s2.fmt, "compact9")
        self.assertAlmostEqual(s2.acc_g[1], -0.7071, places=4)
        self.assertAlmostEqual(s2.gyro_dps[0], 15.2, places=3)

    def test_orientation_agnostic_calibration_and_estimator(self) -> None:
        # Mount IMU at a weird arbitrary 3D orientation (37, -28, 112 deg) + nonzero gyro bias
        sim_imu = SimImuReader(hz=50.0, mount_euler_deg=(37.0, -28.0, 112.0))

        low_accs, low_gyros = [], []
        for _ in range(30):
            s = sim_imu.sample_at_angle(0.0, 0.0, add_noise=False)
            low_accs.append(s.acc_g)
            low_gyros.append(s.gyro_dps)

        bias_est = np.mean(np.vstack(low_gyros), axis=0)
        sweep_rot = np.zeros(3)
        for deg in np.linspace(0.0, 148.0, 50):
            s = sim_imu.sample_at_angle(float(deg), 45.0, add_noise=False)
            sweep_rot += (s.gyro_dps - bias_est) * 0.05

        high_accs = [sim_imu.sample_at_angle(148.0, 0.0, add_noise=False).acc_g for _ in range(30)]

        cal = solve_calibration(low_accs, low_gyros, sweep_rot, high_accs, min_span_deg=45.0)
        self.assertAlmostEqual(cal.theta_max_deg, 148.0, delta=0.5)

        # Verify JSON round-trip
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "cal.json"
            cal.save(p)
            loaded = CalibrationData.load(p)
            self.assertIsNotNone(loaded)
            assert loaded is not None
            self.assertAlmostEqual(loaded.theta_max_deg, cal.theta_max_deg, places=2)

        # Verify FlexionEstimator accurately recovers angles & signed omega across [0, 148] deg
        est = FlexionEstimator(cal)
        for target_deg in [0.0, 45.0, 90.0, 125.0, 148.0]:
            est.reset()
            s = sim_imu.sample_at_angle(target_deg, 30.0, add_noise=False)
            p_est = est.update(s, dt=0.02)
            self.assertAlmostEqual(p_est.theta_deg, target_deg, delta=0.5)
            self.assertAlmostEqual(p_est.omega_dps, 30.0, delta=0.5)

    def test_intent_fsm_transitions_and_latency(self) -> None:
        fsm = IntentFSM(self.cfg)
        # Start below 45 deg -> FREE
        out = fsm.update(theta_deg=20.0, omega_dps=20.0, dt_s=0.02)
        self.assertEqual(out.state, "FREE")

        # Enter assist zone >= 45 deg with upward velocity -> LIFT within <= 100 ms
        for _ in range(4):  # 80 ms
            out = fsm.update(theta_deg=50.0, omega_dps=30.0, dt_s=0.02)
        self.assertEqual(out.state, "LIFT")

        # Stop moving at 110 deg -> HOLD
        for _ in range(4):
            out = fsm.update(theta_deg=110.0, omega_dps=1.0, dt_s=0.02)
        self.assertEqual(out.state, "HOLD")
        self.assertAlmostEqual(out.hold_anchor_deg, 110.0, delta=1.0)

        # Tiny overhead hand tremor (+-2 deg, +-4 dps) should NOT break HOLD
        for i in range(15):
            om = 4.0 * math.sin(i * 0.6)
            out = fsm.update(theta_deg=110.0 + 1.5 * math.sin(i * 0.6), omega_dps=om, dt_s=0.02)
            self.assertEqual(out.state, "HOLD")

        # Deliberate downward nudge -> LOWER within <= 80 ms
        for _ in range(4):
            out = fsm.update(theta_deg=108.0, omega_dps=-18.0, dt_s=0.02)
        self.assertEqual(out.state, "LOWER")

        # Drop below exit hysteresis (40 deg) -> immediate FREE
        out = fsm.update(theta_deg=38.0, omega_dps=-35.0, dt_s=0.02)
        self.assertEqual(out.state, "FREE")

    def test_qp_mpc_constraints_and_speed(self) -> None:
        mpc = ShoulderQPMPC(self.cfg)
        times_ms = []
        prev_tau = 0.0
        for step in range(40):
            st = "LIFT" if step < 15 else ("HOLD" if step < 25 else "LOWER")
            th = math.radians(60.0 + min(step, 15) * 3.0)
            om = math.radians(30.0 if st == "LIFT" else (0.0 if st == "HOLD" else -50.0))
            out = mpc.solve(
                theta_rad=th,
                omega_rad=om,
                intent_state=st,
                hold_anchor_rad=math.radians(105.0),
                lower_target_rads=math.radians(50.0),
                lower_extra_damping_nm=1.5,
                theta_min_rad=0.0,
                theta_max_rad=math.radians(150.0),
                assist_level=0.8,
            )
            times_ms.append(out.solve_ms)
            # Torque within hard bounds
            self.assertGreaterEqual(out.tau_shoulder_nm, self.cfg["mpc"]["tau_shoulder_min_nm"] - 1e-6)
            self.assertLessEqual(out.tau_shoulder_nm, self.cfg["mpc"]["tau_shoulder_max_nm"] + 1e-6)
            # Slew-rate constraint respected
            self.assertLessEqual(abs(out.tau_shoulder_nm - prev_tau), self.cfg["mpc"]["du_max_nm"] + 1e-5)
            prev_tau = out.tau_shoulder_nm

        mean_ms = sum(times_ms) / len(times_ms)
        self.assertLess(mean_ms, 5.0, f"MPC solve too slow: {mean_ms:.2f} ms")

    def test_cpp_daemon_sim_and_safety_watchdog_e2e(self) -> None:
        daemon_bin = ROOT / "daemon_cpp" / "build" / "exo_motor_daemon"
        if not daemon_bin.exists():
            self.skipTest("C++ daemon binary not built yet")

        port = 19101
        proc = subprocess.Popen(
            [str(daemon_bin), "--sim", "--udp-port", str(port), "--hz", "200"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
        )
        client = DaemonIpcClient("127.0.0.1", port)
        try:
            time.sleep(0.6)
            snap = client.send_command("CONTROL", {"op_mode": "bench_track", "imu_ok": 1})
            self.assertTrue(snap.connected)
            self.assertEqual(snap.state, "READY")

            # Enable and command 60 deg tracking
            snap = client.send_command("ENABLE", {"op_mode": "bench_track", "imu_ok": 1})
            self.assertEqual(snap.state, "ACTIVE")
            target_rad = math.radians(60.0)
            for _ in range(40):
                snap = client.send_command("CONTROL", {
                    "op_mode": "bench_track",
                    "intent_state": "LIFT",
                    "q_out_ref": target_rad,
                    "dq_out_ref": 0.0,
                    "tau_out_ff": 0.4,
                    "kp_pid": 2.2,
                    "ki_pid": 0.35,
                    "kd_pid": 0.18,
                    "mit_kd": 0.08,
                    "ff_gain": 0.05,
                    "tau_out_max": 1.5,
                    "dq_out_max": 3.0,
                    "q_out_min": -0.15,
                    "q_out_max": 2.8,
                    "imu_ok": 1,
                })
                time.sleep(0.02)
            # Motor should have moved cleanly toward 60 deg (~1.047 rad)
            self.assertGreater(snap.q_out, 0.4)
            self.assertEqual(snap.state, "ACTIVE")

            # Trigger heartbeat timeout (>250 ms) and confirm graded stop -> FAULT within <0.85 s
            time.sleep(0.85)
            snap = client.send_command("CONTROL", {"op_mode": "bench_track", "imu_ok": 1})
            self.assertEqual(snap.state, "FAULT")
            self.assertEqual(snap.fault_code, "HEARTBEAT_TIMEOUT")
            self.assertAlmostEqual(snap.tau_out_cmd, 0.0, places=4)

            # Reset fault -> READY
            snap = client.send_command("RESET_FAULT", {"op_mode": "bench_track", "imu_ok": 1})
            self.assertEqual(snap.state, "READY")
            self.assertEqual(snap.fault_code, "NONE")
        finally:
            client.close()
            proc.terminate()
            try:
                proc.wait(timeout=2.0)
            except subprocess.TimeoutExpired:
                proc.kill()
            if proc.stdout:
                proc.stdout.close()
            if proc.stderr:
                proc.stderr.close()


if __name__ == "__main__":
    unittest.main()
