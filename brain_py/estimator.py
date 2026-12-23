"""Orientation-agnostic complementary filter in the calibrated shoulder flexion plane."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .calibration import CalibrationData
from .imu_driver import ImuSample


@dataclass
class PoseEstimate:
    theta_deg: float
    theta_rad: float
    omega_dps: float
    omega_rads: float
    theta_acc_deg: float
    acc_norm_g: float


class FlexionEstimator:
    """Fuses projected gyro rate + gravity projection in calibrated (e1, e2) plane.

    Adapts automatically to any IMU sample rate (10 Hz legacy -> 100 Hz upgraded firmware).
    Completely avoids magnetometer interference and Euler gimbal lock.
    """

    def __init__(self, cal: CalibrationData, alpha: float = 0.94, gyro_lpf_hz: float = 8.0):
        self.alpha_base = alpha
        self.gyro_lpf_hz = gyro_lpf_hz
        self._theta_rad: float = 0.0
        self._omega_rads: float = 0.0
        self._initialized: bool = False
        self.set_calibration(cal)

    def set_calibration(self, cal: CalibrationData) -> None:
        self.cal = cal
        self._bias_dps = np.array(cal.gyro_bias_dps, dtype=float)
        self._u = np.array(cal.flexion_axis_u, dtype=float)
        self._e1 = np.array(cal.e1_g_low, dtype=float)
        self._e2 = np.array(cal.e2_perp, dtype=float)
        self._initialized = False

    def reset(self) -> None:
        self._initialized = False
        self._omega_rads = 0.0

    def update(self, sample: ImuSample, dt: float) -> PoseEstimate:
        safe_dt = min(max(dt, 0.002), 0.25)

        # 1. Project bias-removed gyro onto calibrated flexion axis (+ = lift)
        omega_raw_dps = float(np.dot(sample.gyro_dps - self._bias_dps, self._u))
        omega_raw_rads = math.radians(omega_raw_dps)

        # Adaptive 1st-order LPF for clean intent detection
        rc = 1.0 / (2.0 * math.pi * max(self.gyro_lpf_hz, 0.5))
        lpf_a = safe_dt / (rc + safe_dt)
        if not self._initialized:
            self._omega_rads = omega_raw_rads
        else:
            self._omega_rads = lpf_a * omega_raw_rads + (1.0 - lpf_a) * self._omega_rads

        # 2. Compute gravity-only angle in calibrated flexion plane (e1, e2)
        acc_norm = float(np.linalg.norm(sample.acc_g))
        if acc_norm > 0.2:
            g_unit = sample.acc_g / acc_norm
            c_val = float(np.dot(g_unit, self._e1))
            s_val = float(np.dot(g_unit, self._e2))
            theta_acc = math.atan2(s_val, c_val)
        else:
            theta_acc = self._theta_rad

        if not self._initialized:
            # Start near [0, pi] (allow small negative like -10 deg when arm swings slightly back)
            if theta_acc < -math.radians(30.0):
                theta_acc += 2.0 * math.pi
            self._theta_rad = theta_acc
            self._initialized = True
        else:
            # Unwrap theta_acc closest to predicted angle (handles >150 deg cleanly without jumps)
            pred = self._theta_rad + omega_raw_rads * safe_dt
            diff = (theta_acc - pred + math.pi) % (2.0 * math.pi) - math.pi
            theta_acc_unwrapped = pred + diff

            # Rate-consistent complementary weight (time constant tau_cf ~ 0.35 s)
            tau_cf = 0.35
            alpha_dt = tau_cf / (tau_cf + safe_dt)
            # Reduce accelerometer trust during large linear acceleration spikes
            acc_err = abs(acc_norm - 1.0)
            if acc_err > 0.15:
                alpha_dt = min(0.995, alpha_dt + 0.05)

            self._theta_rad = alpha_dt * pred + (1.0 - alpha_dt) * theta_acc_unwrapped

        return PoseEstimate(
            theta_deg=math.degrees(self._theta_rad),
            theta_rad=self._theta_rad,
            omega_dps=math.degrees(self._omega_rads),
            omega_rads=self._omega_rads,
            theta_acc_deg=math.degrees(theta_acc),
            acc_norm_g=acc_norm,
        )
