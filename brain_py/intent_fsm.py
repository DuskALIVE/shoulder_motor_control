"""Four-state intent recognition FSM: FREE / LIFT / HOLD / LOWER with hysteresis & dwell debounce."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Dict


@dataclass
class IntentOutput:
    state: str                 # FREE, LIFT, HOLD, LOWER
    hold_anchor_deg: float     # latched angle when in HOLD
    lower_target_dps: float    # target descent speed (positive magnitude, 30-90 deg/s)
    lower_extra_damping_nm: float


class IntentFSM:
    """Compliant gravity-compensated HOLD + Schmitt-hysteresis / dwell-time 3-state intent FSM.

    Design targets (Report §2.1 & §4):
      - Assist zone: 45 deg .. theta_max (with 5 deg exit hysteresis -> 40 deg)
      - Intent latency <= 100 ms (default dwell_ms = 60 ms)
      - False triggers minimized during overhead hand micro-tremors via deadband + dwell
      - Controlled descent: 30..90 deg/s + adjustable 0..5 N*m damping
    """

    def __init__(self, cfg: Dict[str, Any]):
        self.cfg = cfg["intent_fsm"]
        self.state: str = "FREE"
        self.hold_anchor_deg: float = 0.0
        self.lower_target_dps: float = float(self.cfg["lower_target_dps"])
        self.lower_extra_damping_nm: float = float(self.cfg["lower_extra_damping_nm"])

        self._candidate: str = "FREE"
        self._cand_elapsed_ms: float = 0.0

    def reset(self, theta_deg: float = 0.0) -> None:
        self.state = "FREE"
        self.hold_anchor_deg = theta_deg
        self._candidate = "FREE"
        self._cand_elapsed_ms = 0.0

    def set_lower_speed(self, dps: float) -> float:
        lo = float(self.cfg["lower_min_dps"])
        hi = float(self.cfg["lower_max_dps"])
        self.lower_target_dps = max(lo, min(hi, dps))
        return self.lower_target_dps

    def set_lower_damping(self, nm: float) -> float:
        self.lower_extra_damping_nm = max(0.0, min(5.0, nm))
        return self.lower_extra_damping_nm

    def update(self, theta_deg: float, omega_dps: float, dt_s: float) -> IntentOutput:
        enter_deg = float(self.cfg["assist_enter_deg"])
        exit_deg = float(self.cfg["assist_exit_deg"])
        lift_enter = float(self.cfg["lift_enter_dps"])
        lift_exit = float(self.cfg["lift_exit_dps"])
        lower_enter = float(self.cfg["lower_enter_dps"])
        lower_exit = float(self.cfg["lower_exit_dps"])
        hold_dev = float(self.cfg["hold_deviation_deg"])
        dwell_ms = float(self.cfg["dwell_ms"])
        dt_ms = max(0.0, dt_s * 1000.0)

        desired = self.state

        if self.state == "FREE":
            if theta_deg >= enter_deg:
                desired = "LIFT" if omega_dps >= lift_exit else "HOLD"
        else:
            # Inside assist zone: check hysteresis exit back to FREE
            if theta_deg <= exit_deg:
                desired = "FREE"
            elif self.state == "HOLD":
                # Deliberate upward or downward nudge (angular velocity OR gentle angle drift)
                if omega_dps >= lift_enter or (theta_deg - self.hold_anchor_deg) >= hold_dev:
                    desired = "LIFT"
                elif omega_dps <= lower_enter or (theta_deg - self.hold_anchor_deg) <= -hold_dev:
                    desired = "LOWER"
            elif self.state == "LIFT":
                if omega_dps <= lower_enter:
                    desired = "LOWER"
                elif abs(omega_dps) <= lift_exit:
                    desired = "HOLD"
            elif self.state == "LOWER":
                if omega_dps >= lift_enter:
                    desired = "LIFT"
                elif abs(omega_dps) <= abs(lower_exit):
                    desired = "HOLD"

        # Dwell debounce (immediate exit to FREE when below exit_deg for safety/feel)
        if desired == self.state:
            self._candidate = self.state
            self._cand_elapsed_ms = 0.0
        elif desired == "FREE":
            self.state = "FREE"
            self._candidate = "FREE"
            self._cand_elapsed_ms = 0.0
        else:
            if desired != self._candidate:
                self._candidate = desired
                self._cand_elapsed_ms = dt_ms
            else:
                self._cand_elapsed_ms += dt_ms

            if self._cand_elapsed_ms >= dwell_ms:
                self.state = desired
                self._cand_elapsed_ms = 0.0
                if self.state == "HOLD":
                    self.hold_anchor_deg = theta_deg

        return IntentOutput(
            state=self.state,
            hold_anchor_deg=self.hold_anchor_deg,
            lower_target_dps=self.lower_target_dps,
            lower_extra_damping_nm=self.lower_extra_damping_nm,
        )
