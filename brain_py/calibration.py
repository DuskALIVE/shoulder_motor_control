"""Two-point + slow-lift automatic flexion-axis IMU calibration with JSON persistence.

Procedure (orientation-agnostic, magnetometer-free):
  1. HOLD_LOW  (2 s): Arm hangs naturally (theta = 0 deg).
                      Records gyro bias b_g and lower gravity unit vector g_low.
                      Optionally records motor encoder q_motor_low (in freewheel).
  2. LIFT_SWEEP     : User slowly raises arm to comfortable overhead upper limit.
                      Accumulates net rotation vector r_sweep = sum((w - b_g) * dt).
  3. HOLD_HIGH (2 s): Arm holds still at upper limit (e.g., 145-155 deg).
                      Records upper gravity unit vector g_high and optional q_motor_high.
  4. SOLVE          : Computes flexion axis u_hat from g_low x g_high oriented with r_sweep
                      (falls back to r_sweep if span is near 180 deg), builds flexion plane
                      (e1 = g_low, e2 = -(u_hat x g_low)), computes calibrated span
                      [theta_min_deg = 0, theta_max_deg], and saves JSON.
"""

from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass, asdict
from pathlib import Path
from typing import List, Optional, Tuple

import numpy as np

from .imu_driver import ImuSample


@dataclass
class CalibrationData:
    gyro_bias_dps: List[float]
    flexion_axis_u: List[float]   # unit vector in IMU body frame (+omega = lifting)
    e1_g_low: List[float]         # unit gravity vector at 0 deg (lower limit)
    e2_perp: List[float]          # -(u_hat x e1_g_low), unit vector at +90 deg
    theta_min_deg: float = 0.0
    theta_max_deg: float = 150.0
    motor_q_low: Optional[float] = None
    motor_q_high: Optional[float] = None
    calibrated_at: str = ""

    def save(self, path: str | Path) -> None:
        p = Path(path)
        p.parent.mkdir(parents=True, exist_ok=True)
        with p.open("w", encoding="utf-8") as f:
            json.dump(asdict(self), f, indent=2, ensure_ascii=False)

    @classmethod
    def load(cls, path: str | Path) -> Optional["CalibrationData"]:
        p = Path(path)
        if not p.exists():
            return None
        with p.open("r", encoding="utf-8") as f:
            d = json.load(f)
        return cls(**d)

    @classmethod
    def default_fallback(cls, max_deg: float = 150.0) -> "CalibrationData":
        """Fallback matching Report / Pi flat mounting (X-axis flexion, Z pointing down)."""
        return cls(
            gyro_bias_dps=[2.1, 1.7, -0.25],
            flexion_axis_u=[1.0, 0.0, 0.0],
            e1_g_low=[0.0, 0.0, -1.0],
            e2_perp=[0.0, -1.0, 0.0],
            theta_min_deg=0.0,
            theta_max_deg=max_deg,
            calibrated_at="default_fallback",
        )


def solve_calibration(
    low_accs: List[np.ndarray],
    low_gyros: List[np.ndarray],
    sweep_rot_vec: np.ndarray,
    high_accs: List[np.ndarray],
    min_span_deg: float = 45.0,
    motor_q_low: Optional[float] = None,
    motor_q_high: Optional[float] = None,
) -> CalibrationData:
    if len(low_accs) < 3 or len(high_accs) < 3:
        raise ValueError("Not enough static samples for low/high calibration poses.")

    b_g = np.mean(np.vstack(low_gyros), axis=0)
    g_low = np.mean(np.vstack(low_accs), axis=0)
    g_high = np.mean(np.vstack(high_accs), axis=0)

    g_low_n = np.linalg.norm(g_low)
    g_high_n = np.linalg.norm(g_high)
    if g_low_n < 0.3 or g_high_n < 0.3:
        raise ValueError("Accelerometer gravity magnitude too small during calibration.")
    e1 = g_low / g_low_n
    g_h = g_high / g_high_n

    # Geometric cross product: for +theta rotation around u_hat, g_low x g_high = -sin(theta) * u_hat
    cross_vec = np.cross(e1, g_h)
    cross_norm = float(np.linalg.norm(cross_vec))
    sweep_norm = float(np.linalg.norm(sweep_rot_vec))

    if cross_norm > 0.20:
        # Use geometric gravity plane normal; orient sign with sweep gyro if available
        u_hat = -cross_vec / cross_norm
        if sweep_norm > 5.0 and float(np.dot(u_hat, sweep_rot_vec)) < 0.0:
            u_hat = -u_hat
    elif sweep_norm > 10.0:
        # Near 180 deg span where cross product vanishes -> rely on sweep gyro axis
        u_hat = sweep_rot_vec / sweep_norm
    else:
        raise ValueError("Arm sweep too small to determine flexion axis (cross & gyro both tiny).")

    # Orthogonalize u_hat to e1 so (e1, e2, u_hat) forms a clean right-handed triad
    u_hat = u_hat - float(np.dot(u_hat, e1)) * e1
    u_norm = float(np.linalg.norm(u_hat))
    if u_norm < 1e-4:
        raise ValueError("Degenerate flexion axis collinear with gravity.")
    u_hat = u_hat / u_norm

    e2 = -np.cross(u_hat, e1)
    e2 = e2 / float(np.linalg.norm(e2))

    # Measure calibrated angular span in [0, 180] deg
    c_val = float(np.dot(g_h, e1))
    s_val = float(np.dot(g_h, e2))
    span_rad = math.atan2(s_val, c_val)
    if span_rad < 0.0:
        span_rad += 2.0 * math.pi
    span_deg = math.degrees(span_rad)
    # Guard against accidental >180 wrap when arm raised slightly past vertical
    if span_deg > 185.0:
        span_deg = 360.0 - span_deg

    if span_deg < min_span_deg:
        raise ValueError(f"Calibrated span {span_deg:.1f} deg < minimum {min_span_deg:.1f} deg.")

    return CalibrationData(
        gyro_bias_dps=[round(float(x), 5) for x in b_g],
        flexion_axis_u=[round(float(x), 6) for x in u_hat],
        e1_g_low=[round(float(x), 6) for x in e1],
        e2_perp=[round(float(x), 6) for x in e2],
        theta_min_deg=0.0,
        theta_max_deg=round(min(span_deg, 175.0), 2),
        motor_q_low=None if motor_q_low is None else round(float(motor_q_low), 5),
        motor_q_high=None if motor_q_high is None else round(float(motor_q_high), 5),
        calibrated_at=time.strftime("%Y-%m-%d %H:%M:%S"),
    )


class CalibrationSession:
    """Interactive non-blocking state machine driven by the main brain loop."""

    def __init__(self, hold_sec: float = 2.0, min_span_deg: float = 45.0, sync_motor: bool = False):
        self.hold_sec = hold_sec
        self.min_span_deg = min_span_deg
        self.sync_motor = sync_motor
        self.stage: str = "IDLE"  # IDLE, HOLD_LOW, WAIT_HIGH_TRIGGER, HOLD_HIGH, DONE, FAILED
        self.message: str = "Not started"
        self.result: Optional[CalibrationData] = None
        self._stage_t0: float = 0.0
        self._last_sample_t: Optional[float] = None
        self._low_accs: List[np.ndarray] = []
        self._low_gyros: List[np.ndarray] = []
        self._low_q_motor: List[float] = []
        self._sweep_rot = np.zeros(3, dtype=float)
        self._bias_est = np.zeros(3, dtype=float)
        self._high_accs: List[np.ndarray] = []
        self._high_q_motor: List[float] = []

    def start(self) -> None:
        self.stage = "HOLD_LOW"
        self._stage_t0 = time.monotonic()
        self._last_sample_t = None
        self._low_accs.clear()
        self._low_gyros.clear()
        self._low_q_motor.clear()
        self._sweep_rot = np.zeros(3, dtype=float)
        self._high_accs.clear()
        self._high_q_motor.clear()
        self.result = None
        self.message = f"Step 1/2: 请保持手臂自然下垂静止 {self.hold_sec:.1f} 秒..."

    def confirm_upper_pose(self) -> None:
        """Called by user (CLI/Web button) once arm has been raised to comfortable upper limit."""
        if self.stage == "WAIT_HIGH_TRIGGER":
            self.stage = "HOLD_HIGH"
            self._stage_t0 = time.monotonic()
            self._high_accs.clear()
            self._high_q_motor.clear()
            self.message = f"Step 2/2: 请在上限位保持静止 {self.hold_sec:.1f} 秒..."

    def cancel(self) -> None:
        self.stage = "IDLE"
        self.message = "标定已取消"

    def feed(self, sample: ImuSample, motor_q_out: Optional[float] = None) -> Tuple[str, str]:
        now = time.monotonic()
        if self.stage == "HOLD_LOW":
            self._low_accs.append(sample.acc_g.copy())
            self._low_gyros.append(sample.gyro_dps.copy())
            if self.sync_motor and motor_q_out is not None:
                self._low_q_motor.append(motor_q_out)
            elapsed = now - self._stage_t0
            if elapsed >= self.hold_sec and len(self._low_accs) >= 5:
                self._bias_est = np.mean(np.vstack(self._low_gyros), axis=0)
                self._last_sample_t = now
                self.stage = "WAIT_HIGH_TRIGGER"
                self.message = "下限位已采集！请缓慢抬臂至舒适上限位，到位后点击「确认上限位」(或按 Enter)。"
            else:
                self.message = f"Step 1/2 下限位采样中 ({elapsed:.1f}/{self.hold_sec:.1f}s, {len(self._low_accs)}帧)..."

        elif self.stage == "WAIT_HIGH_TRIGGER":
            if self._last_sample_t is not None:
                dt = min(max(now - self._last_sample_t, 0.0), 0.25)
                self._sweep_rot += (sample.gyro_dps - self._bias_est) * dt
            self._last_sample_t = now

        elif self.stage == "HOLD_HIGH":
            self._high_accs.append(sample.acc_g.copy())
            if self.sync_motor and motor_q_out is not None:
                self._high_q_motor.append(motor_q_out)
            elapsed = now - self._stage_t0
            if elapsed >= self.hold_sec and len(self._high_accs) >= 5:
                try:
                    mq_low = float(np.median(self._low_q_motor)) if self._low_q_motor else None
                    mq_high = float(np.median(self._high_q_motor)) if self._high_q_motor else None
                    self.result = solve_calibration(
                        low_accs=self._low_accs,
                        low_gyros=self._low_gyros,
                        sweep_rot_vec=self._sweep_rot,
                        high_accs=self._high_accs,
                        min_span_deg=self.min_span_deg,
                        motor_q_low=mq_low,
                        motor_q_high=mq_high,
                    )
                    self.stage = "DONE"
                    self.message = (
                        f"标定完成！行程 [0°, {self.result.theta_max_deg:.1f}°]，"
                        f"屈曲轴 u={self.result.flexion_axis_u}"
                    )
                except Exception as exc:
                    self.stage = "FAILED"
                    self.message = f"标定失败: {exc}"
            else:
                self.message = f"Step 2/2 上限位采样中 ({elapsed:.1f}/{self.hold_sec:.1f}s, {len(self._high_accs)}帧)..."

        return self.stage, self.message
