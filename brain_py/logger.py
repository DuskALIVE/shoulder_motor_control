"""High-precision CSV telemetry logger for experiment analysis and defense plotting."""

from __future__ import annotations

import csv
import datetime
from pathlib import Path
from typing import Any, Dict


CSV_FIELDS = [
    "t_rel_s",
    "imu_hz",
    "imu_age_ms",
    "theta_deg",
    "theta_acc_deg",
    "omega_dps",
    "intent_state",
    "hold_anchor_deg",
    "mpc_theta_ref_deg",
    "mpc_omega_ref_dps",
    "mpc_tau_shoulder_nm",
    "mpc_tau_gravity_nm",
    "mpc_solve_ms",
    "op_mode",
    "assist_level",
    "lower_target_dps",
    "daemon_state",
    "fault_code",
    "motor_q_out_rad",
    "motor_dq_out_rads",
    "motor_q_ref_rad",
    "motor_tau_cmd_nm",
    "motor_tau_meas_nm",
    "motor_temp_c",
]


class TelemetryLogger:
    def __init__(self, log_dir: str | Path = "logs"):
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = self.log_dir / f"exo_run_{stamp}.csv"
        self._fp = self.path.open("w", newline="", encoding="utf-8-sig")
        self._writer = csv.DictWriter(self._fp, fieldnames=CSV_FIELDS)
        self._writer.writeheader()
        self._rows = 0

    def write(self, row: Dict[str, Any]) -> None:
        self._writer.writerow({k: row.get(k, "") for k in CSV_FIELDS})
        self._rows += 1
        if self._rows % 25 == 0:
            self._fp.flush()

    def close(self) -> None:
        try:
            self._fp.flush()
            self._fp.close()
        except Exception:
            pass
