"""Configuration loading and biomechanics / cable-transmission kinematic helpers."""

from __future__ import annotations

import json
import math
from pathlib import Path
from typing import Any, Dict, Optional


def load_config(path: str | Path) -> Dict[str, Any]:
    p = Path(path)
    with p.open("r", encoding="utf-8") as f:
        return json.load(f)


def gravity_torque_shoulder(theta_rad: float, cfg: Dict[str, Any],
                            assist_level: Optional[float] = None) -> float:
    """Compute shoulder gravity torque T(theta) = g * (Sigma m*r + m_tool*L_tool) * sin(theta).

    Matches Report Appendix 2:
      - naked arm (tool=0): peak 9.82 N*m at 90 deg
      - 1 kg tool:          peak 16.19 N*m at 90 deg
    """
    bio = cfg["biomechanics"]
    g = float(bio["gravity_mps2"])
    arm_mr = float(bio["arm_static_moment_kgm"])
    tool_m = float(bio["tool_mass_kg"])
    tool_l = float(bio["tool_moment_arm_m"])
    lvl = float(bio["assist_level"] if assist_level is None else assist_level)
    sin_th = math.sin(max(0.0, min(math.pi, theta_rad)))
    return lvl * g * (arm_mr + tool_m * tool_l) * sin_th


def shoulder_torque_to_motor(tau_shoulder_nm: float, op_mode: str, cfg: Dict[str, Any]) -> float:
    """Convert desired shoulder assist torque (N*m) to motor output-shaft torque (N*m)."""
    tr = cfg["transmission"]
    if op_mode == "exo_coupled":
        lever = float(tr["cuff_lever_arm_m"])
        corr = float(tr["rod_angle_correction"])
        eta = float(tr["efficiency"])
        drum_r = float(tr["drum_radius_m"])
        f_rod = (tau_shoulder_nm / lever) * corr
        f_rope = f_rod / eta
        return f_rope * drum_r
    # Safe scaled torque for bench_track / bench_torque_feel
    return tau_shoulder_nm * float(tr["bench_torque_scale"])


def shoulder_angle_to_motor(theta_rad: float, theta_min_rad: float, theta_max_rad: float,
                            op_mode: str, cfg: Dict[str, Any],
                            motor_cal_low: Optional[float] = None,
                            motor_cal_high: Optional[float] = None) -> float:
    """Map shoulder flexion angle (rad) to motor output-shaft target angle (rad)."""
    tr = cfg["transmission"]
    if op_mode == "exo_coupled":
        if (motor_cal_low is not None and motor_cal_high is not None
                and abs(theta_max_rad - theta_min_rad) > 1e-3):
            frac = (theta_rad - theta_min_rad) / (theta_max_rad - theta_min_rad)
            return motor_cal_low + frac * (motor_cal_high - motor_cal_low)
        lever = float(tr["cuff_lever_arm_m"])
        drum_r = float(tr["drum_radius_m"])
        corr = float(tr["rod_angle_correction"])
        return (theta_rad - theta_min_rad) * (lever / (drum_r * corr))
    return (theta_rad - theta_min_rad) * float(tr["bench_angle_scale"])


def shoulder_omega_to_motor(omega_rads: float, theta_min_rad: float, theta_max_rad: float,
                            op_mode: str, cfg: Dict[str, Any],
                            motor_cal_low: Optional[float] = None,
                            motor_cal_high: Optional[float] = None) -> float:
    """Map shoulder angular velocity (rad/s) to motor output-shaft angular velocity (rad/s)."""
    tr = cfg["transmission"]
    if op_mode == "exo_coupled":
        if (motor_cal_low is not None and motor_cal_high is not None
                and abs(theta_max_rad - theta_min_rad) > 1e-3):
            slope = (motor_cal_high - motor_cal_low) / (theta_max_rad - theta_min_rad)
            return omega_rads * slope
        lever = float(tr["cuff_lever_arm_m"])
        drum_r = float(tr["drum_radius_m"])
        corr = float(tr["rod_angle_correction"])
        return omega_rads * (lever / (drum_r * corr))
    return omega_rads * float(tr["bench_angle_scale"])
