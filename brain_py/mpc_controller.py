"""Lightweight constrained linear QP-MPC in pure NumPy (zero external solver dependency).

Model (1-DOF equivalent shoulder flexion around gravity-compensated operating point):
    x_{k+1} = A x_k + B u_k,    x_k = [theta_k, omega_k]^T
    tau_assist_k = tau_g(theta_k) + u_k

Explicitly enforces over horizon N:
  - Torque amplitude limits:      tau_min <= tau_g + u_k <= tau_max
  - Torque slew-rate smoothing:   |u_k - u_{k-1}| <= du_max  (eliminates state-switch jerk)
  - Soft upper/lower angle guard: predictive deceleration near [theta_min + margin, theta_max - margin]
  - Controlled descent corridor:  30..90 deg/s in LOWER + adjustable extra damping

Solved via warm-started FISTA (Accelerated Projected Gradient) in < 0.35 ms on Raspberry Pi 5.
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Any, Dict, List

import numpy as np

from .config import gravity_torque_shoulder


@dataclass
class MpcOutput:
    theta_ref_rad: float
    omega_ref_rad: float
    tau_shoulder_nm: float
    tau_gravity_nm: float
    tau_residual_nm: float
    solve_ms: float
    horizon_theta_deg: List[float]


class ShoulderQPMPC:
    def __init__(self, cfg: Dict[str, Any]):
        self.cfg = cfg
        m = cfg["mpc"]
        bio = cfg["biomechanics"]
        self.N: int = int(m["horizon"])
        self.dt: float = float(m["dt_s"])
        self.max_iters: int = int(m["max_iters"])
        self.du_max: float = float(m["du_max_nm"])
        self.tau_min: float = float(m["tau_shoulder_min_nm"])
        self.tau_max: float = float(m["tau_shoulder_max_nm"])
        self.soft_margin_rad: float = math.radians(float(m["soft_margin_deg"]))
        self.weights: Dict[str, Dict[str, float]] = m["weights"]

        J = float(bio["arm_inertia_kgm2"])
        b = float(bio["arm_damping_nms_rad"])

        # Discrete double-integrator with viscous damping
        self.A = np.array([
            [1.0, self.dt],
            [0.0, max(0.0, 1.0 - (b / J) * self.dt)],
        ], dtype=float)
        self.B = np.array([
            [0.5 * self.dt * self.dt / J],
            [self.dt / J],
        ], dtype=float)

        # Condensed prediction matrices: X (2N,) = Phi @ x0 + Gamma @ U (N,)
        self.Phi = np.zeros((2 * self.N, 2), dtype=float)
        self.Gamma = np.zeros((2 * self.N, self.N), dtype=float)
        A_pow = np.eye(2)
        for k in range(self.N):
            A_pow = A_pow @ self.A
            self.Phi[2 * k:2 * k + 2, :] = A_pow
            A_j = np.eye(2)
            for j in range(k, -1, -1):
                self.Gamma[2 * k:2 * k + 2, j:j + 1] = A_j @ self.B
                A_j = A_j @ self.A

        # First-difference matrix D for torque slew-rate penalty: (D U - d0)_k = u_k - u_{k-1}
        self.D = np.eye(self.N, dtype=float)
        for k in range(1, self.N):
            self.D[k, k - 1] = -1.0

        self._prev_u_seq = np.zeros(self.N, dtype=float)
        self._last_tau_cmd: float = 0.0

        # Precompute Hessian & Lipschitz step size per FSM state
        self._H: Dict[str, np.ndarray] = {}
        self._L_inv: Dict[str, float] = {}
        self._Q_diag: Dict[str, np.ndarray] = {}
        self._R_du: Dict[str, float] = {}
        for st, w in self.weights.items():
            q_diag = np.tile(np.array([float(w["q_theta"]), float(w["q_omega"])]), self.N)
            r_u = float(w["r_u"])
            r_du = float(w["r_du"])
            q_gamma = q_diag[:, None] * self.Gamma
            H = np.einsum("ki,kj->ij", self.Gamma, q_gamma) + r_u * np.eye(self.N) + r_du * np.einsum("ki,kj->ij", self.D, self.D)
            eig_max = float(np.linalg.eigvalsh(H)[-1])
            self._H[st] = H
            self._L_inv[st] = 1.0 / max(eig_max, 1e-4)
            self._Q_diag[st] = q_diag
            self._R_du[st] = r_du

    def reset(self) -> None:
        self._prev_u_seq = np.zeros(self.N, dtype=float)
        self._last_tau_cmd = 0.0

    def _build_reference_trajectory(
        self,
        theta_rad: float,
        omega_rad: float,
        intent_state: str,
        hold_anchor_rad: float,
        lower_target_rads: float,
        theta_min_rad: float,
        theta_max_rad: float,
    ) -> np.ndarray:
        """Build 2N-vector X_ref over prediction horizon with predictive soft-limit braking."""
        x_ref = np.zeros(2 * self.N, dtype=float)
        lo_soft = theta_min_rad + self.soft_margin_rad
        hi_soft = max(lo_soft + 0.1, theta_max_rad - self.soft_margin_rad)

        th = theta_rad
        for k in range(self.N):
            if intent_state == "FREE":
                om_ref = 0.0
                th_ref = th
            elif intent_state == "HOLD":
                # Compliant hold around anchor clamped within safe soft envelope
                th_ref = min(max(hold_anchor_rad, lo_soft), hi_soft)
                om_ref = 0.0
            elif intent_state == "LIFT":
                # Smoothly follow user's upward motion while braking near upper soft limit
                om_des = max(0.0, min(omega_rad, math.radians(100.0)))
                dist_hi = hi_soft - th
                if dist_hi < math.radians(15.0):
                    scale = max(0.0, dist_hi / math.radians(15.0))
                    om_des *= scale
                th = min(hi_soft, th + om_des * self.dt)
                th_ref = th
                om_ref = om_des
            else:  # LOWER
                # Controlled descent at configured 30..90 deg/s, smoothly decelerating near lower soft limit
                om_des = -abs(lower_target_rads)
                dist_lo = th - lo_soft
                if dist_lo < math.radians(15.0):
                    scale = max(0.0, dist_lo / math.radians(15.0))
                    om_des *= scale
                th = max(lo_soft, th + om_des * self.dt)
                th_ref = th
                om_ref = om_des

            x_ref[2 * k] = th_ref
            x_ref[2 * k + 1] = om_ref
        return x_ref

    def _project_constraints(self, u: np.ndarray, u_prev0: float, u_lo: float, u_hi: float) -> np.ndarray:
        """Project sequence onto box constraints [u_lo, u_hi] and slew-rate |u_k - u_{k-1}| <= du_max."""
        out = np.clip(u, u_lo, u_hi)
        prev = u_prev0
        for k in range(self.N):
            lo = max(u_lo, prev - self.du_max)
            hi = min(u_hi, prev + self.du_max)
            if out[k] < lo:
                out[k] = lo
            elif out[k] > hi:
                out[k] = hi
            prev = out[k]
        return out

    def solve(
        self,
        theta_rad: float,
        omega_rad: float,
        intent_state: str,
        hold_anchor_rad: float,
        lower_target_rads: float,
        lower_extra_damping_nm: float,
        theta_min_rad: float,
        theta_max_rad: float,
        assist_level: float,
    ) -> MpcOutput:
        t0 = time.perf_counter()

        tau_g = gravity_torque_shoulder(theta_rad, self.cfg, assist_level=assist_level)

        if intent_state == "FREE":
            # Smoothly slew shoulder torque to zero in free zone (<45 deg)
            tau_cmd = max(0.0, self._last_tau_cmd - self.du_max) if self._last_tau_cmd > 0 else min(
                0.0, self._last_tau_cmd + self.du_max
            )
            self._last_tau_cmd = tau_cmd
            self._prev_u_seq[:] = 0.0
            return MpcOutput(
                theta_ref_rad=theta_rad,
                omega_ref_rad=0.0,
                tau_shoulder_nm=tau_cmd,
                tau_gravity_nm=0.0,
                tau_residual_nm=tau_cmd,
                solve_ms=(time.perf_counter() - t0) * 1000.0,
                horizon_theta_deg=[math.degrees(theta_rad)] * self.N,
            )

        st_key = intent_state if intent_state in self._H else "HOLD"
        x0 = np.array([theta_rad, omega_rad], dtype=float)
        x_ref = self._build_reference_trajectory(
            theta_rad, omega_rad, intent_state,
            hold_anchor_rad, lower_target_rads, theta_min_rad, theta_max_rad,
        )

        # Residual torque bounds around gravity feedforward
        u_lo = self.tau_min - tau_g
        u_hi = self.tau_max - tau_g
        u_prev0 = float(np.clip(self._last_tau_cmd - tau_g, u_lo, u_hi))

        # Linear gradient term g = Gamma^T Q (Phi x0 - x_ref) - r_du * D^T d0
        err_free = self.Phi @ x0 - x_ref
        d0 = np.zeros(self.N, dtype=float)
        d0[0] = u_prev0
        g_vec = self.Gamma.T @ (self._Q_diag[st_key] * err_free) - self._R_du[st_key] * (self.D.T @ d0)

        H = self._H[st_key]
        step = self._L_inv[st_key]

        # Warm-started FISTA (Accelerated Projected Gradient)
        u = np.empty(self.N, dtype=float)
        u[:-1] = self._prev_u_seq[1:]
        u[-1] = self._prev_u_seq[-1]
        u = self._project_constraints(u, u_prev0, u_lo, u_hi)
        y = u.copy()
        t_fista = 1.0

        for _ in range(self.max_iters):
            grad = H @ y + g_vec
            u_next = self._project_constraints(y - step * grad, u_prev0, u_lo, u_hi)
            t_next = 0.5 * (1.0 + math.sqrt(1.0 + 4.0 * t_fista * t_fista))
            y = u_next + ((t_fista - 1.0) / t_next) * (u_next - u)
            if float(np.max(np.abs(u_next - u))) < 1e-4:
                u = u_next
                break
            u = u_next
            t_fista = t_next

        self._prev_u_seq = u
        x_pred = self.Phi @ x0 + self.Gamma @ u

        # Optional adjustable descent feel damping (0..5 N*m per Report §2.1)
        damp_extra = 0.0
        if intent_state == "LOWER" and omega_rad < 0.0:
            # Opposes downward motion slightly to tune "weightless / cushioned" feel
            damp_extra = lower_extra_damping_nm * min(1.0, abs(omega_rad) / math.radians(60.0))

        tau_total = float(np.clip(tau_g + u[0] + damp_extra, self.tau_min, self.tau_max))
        # Final slew guard across mode transitions
        tau_total = float(np.clip(tau_total, self._last_tau_cmd - self.du_max, self._last_tau_cmd + self.du_max))
        self._last_tau_cmd = tau_total

        horizon_deg = [round(math.degrees(float(x_pred[2 * k])), 2) for k in range(self.N)]
        return MpcOutput(
            theta_ref_rad=float(x_pred[0]),
            omega_ref_rad=float(x_pred[1]),
            tau_shoulder_nm=tau_total,
            tau_gravity_nm=tau_g,
            tau_residual_nm=tau_total - tau_g,
            solve_ms=(time.perf_counter() - t0) * 1000.0,
            horizon_theta_deg=horizon_deg,
        )
