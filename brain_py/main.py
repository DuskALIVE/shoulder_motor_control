#!/usr/bin/env python3
"""exo_brain — 50 Hz upper-layer orchestrator (IMU + Calibration + Intent FSM + QP-MPC + CLI + Web UI)."""

from __future__ import annotations

import argparse
import collections
import math
import select
import signal
import sys
import termios
import threading
import time
import tty
from pathlib import Path
from typing import Any, Deque, Dict, Optional

from .calibration import CalibrationData, CalibrationSession
from .config import (
    load_config,
    shoulder_angle_to_motor,
    shoulder_omega_to_motor,
    shoulder_torque_to_motor,
)
from .estimator import FlexionEstimator
from .imu_driver import SerialImuReader, SimImuReader
from .intent_fsm import IntentFSM
from .ipc_client import DaemonIpcClient
from .logger import TelemetryLogger
from .mpc_controller import ShoulderQPMPC
from .web_dashboard import WebDashboardServer


class ExoBrain:
    def __init__(
        self,
        cfg: Dict[str, Any],
        project_root: Path,
        sim_imu: bool = False,
        op_mode: str = "bench_track",
        enable_web: bool = True,
        enable_log: bool = True,
        sync_motor_cal: bool = False,
        auto_enable: bool = False,
    ):
        self.cfg = cfg
        self.root = project_root
        self.sim_imu = sim_imu
        self.op_mode = op_mode
        self.assist_level = float(cfg["biomechanics"]["assist_level"])
        self.sync_motor_cal = sync_motor_cal
        self.auto_enable = auto_enable

        self.cal_path = self.root / cfg["imu"]["calibration_file"]
        loaded_cal = CalibrationData.load(self.cal_path)
        self.cal: CalibrationData = loaded_cal if loaded_cal is not None else CalibrationData.default_fallback(
            float(cfg["imu"]["cal_default_max_deg"])
        )
        self.cal_session = CalibrationSession(
            hold_sec=float(cfg["imu"]["cal_hold_sec"]),
            min_span_deg=float(cfg["imu"]["cal_min_span_deg"]),
            sync_motor=sync_motor_cal,
        )

        self.imu = SimImuReader(hz=50.0, mount_euler_deg=(0.0, 0.0, 0.0)) if sim_imu else SerialImuReader(
            port=str(cfg["imu"]["port"]),
            baud=int(cfg["imu"]["baud"]),
        )
        self.estimator = FlexionEstimator(
            self.cal,
            alpha=float(cfg["imu"]["complementary_alpha"]),
            gyro_lpf_hz=float(cfg["imu"]["gyro_lpf_hz"]),
        )
        self.fsm = IntentFSM(cfg)
        self.mpc = ShoulderQPMPC(cfg)
        self.ipc = DaemonIpcClient(
            host=str(cfg["ipc"]["daemon_host"]),
            port=int(cfg["ipc"]["daemon_port"]),
        )
        self.logger: Optional[TelemetryLogger] = TelemetryLogger(self.root / "logs") if enable_log else None

        hist_n = int(cfg["web"]["history_len"])
        self._lock = threading.Lock()
        self._latest_state: Dict[str, Any] = {}
        self._history: Dict[str, Deque[float]] = {
            "theta_deg": collections.deque(maxlen=hist_n),
            "mpc_theta_ref_deg": collections.deque(maxlen=hist_n),
            "motor_q_deg": collections.deque(maxlen=hist_n),
            "tau_shoulder": collections.deque(maxlen=hist_n),
            "tau_gravity": collections.deque(maxlen=hist_n),
            "tau_motor_cmd": collections.deque(maxlen=hist_n),
        }

        self._running = True
        self._pending_daemon_cmds: Deque[str] = collections.deque()
        self._web: Optional[WebDashboardServer] = None
        if enable_web:
            self._web = WebDashboardServer(
                host=str(cfg["web"]["host"]),
                port=int(cfg["web"]["port"]),
                state_provider=self.get_web_state,
                action_handler=self.handle_action,
            )

    def get_web_state(self) -> Dict[str, Any]:
        with self._lock:
            return {
                "latest": dict(self._latest_state),
                "history": {k: list(v) for k, v in self._history.items()},
            }

    def handle_action(self, req: Dict[str, Any]) -> Dict[str, Any]:
        act = str(req.get("action", ""))
        with self._lock:
            if act == "estop":
                self._pending_daemon_cmds.append("ESTOP")
            elif act == "enable":
                self._pending_daemon_cmds.append("ENABLE")
            elif act == "disable":
                self._pending_daemon_cmds.append("DISABLE")
            elif act == "reset_fault":
                self._pending_daemon_cmds.append("RESET_FAULT")
                self.fsm.reset()
                self.mpc.reset()
            elif act == "zero_motor":
                self._pending_daemon_cmds.append("ZERO_MOTOR")
            elif act == "cal_start":
                if self.sync_motor_cal:
                    self._pending_daemon_cmds.append("FREEWHEEL_CAL")
                else:
                    self._pending_daemon_cmds.append("DISABLE")
                self.cal_session.start()
            elif act == "cal_confirm_high":
                self.cal_session.confirm_upper_pose()
            elif act == "cal_cancel":
                self.cal_session.cancel()
                self._pending_daemon_cmds.append("DISABLE")
            elif act == "set_mode":
                m = str(req.get("mode", ""))
                if m in self.cfg["modes"]:
                    self.op_mode = m
                    self.mpc.reset()
            elif act == "set_assist":
                lvl = float(req.get("level", self.assist_level))
                self.assist_level = max(0.0, min(1.0, lvl))
            elif act == "set_lower_speed":
                self.fsm.set_lower_speed(float(req.get("dps", 50.0)))
            elif act == "set_lower_damping":
                self.fsm.set_lower_damping(float(req.get("nm", 1.5)))
            else:
                return {"ok": False, "error": f"unknown action {act}"}
        return {"ok": True, "action": act}

    def _print_cli_help(self) -> None:
        print(
            "\n[exo_brain] 快捷键: [Space]=急停 | e=使能 | d=卸力 | r=复位故障 | z=电机回零 | "
            "c=开始/确认标定 | 0/1/2/3=助力档(0/40/70/100%) | m=切模式 | +/-=调缓降速度 | q=退出"
        )
        if self._web is not None:
            print(f"[exo_brain] Web 监控面板已启动: http://<树莓派IP>:{self.cfg['web']['port']}/")
        if self.logger is not None:
            print(f"[exo_brain] CSV 日志记录路径: {self.logger.path}")

    def _process_key(self, ch: str) -> None:
        if ch == " ":
            self.handle_action({"action": "estop"})
        elif ch == "e":
            self.handle_action({"action": "enable"})
        elif ch == "d":
            self.handle_action({"action": "disable"})
        elif ch == "r":
            self.handle_action({"action": "reset_fault"})
        elif ch == "z":
            self.handle_action({"action": "zero_motor"})
        elif ch in ("c", "\r", "\n"):
            if self.cal_session.stage == "WAIT_HIGH_TRIGGER":
                self.handle_action({"action": "cal_confirm_high"})
            elif ch == "c":
                self.handle_action({"action": "cal_start"})
        elif ch in ("0", "1", "2", "3"):
            lvl = float(self.cfg["biomechanics"]["assist_presets"][ch])
            self.handle_action({"action": "set_assist", "level": lvl})
        elif ch == "m":
            modes = ["bench_track", "bench_torque_feel", "exo_coupled"]
            nxt = modes[(modes.index(self.op_mode) + 1) % len(modes)]
            self.handle_action({"action": "set_mode", "mode": nxt})
        elif ch in ("+", "="):
            self.handle_action({"action": "set_lower_speed", "dps": self.fsm.lower_target_dps + 10.0})
        elif ch in ("-", "_"):
            self.handle_action({"action": "set_lower_speed", "dps": self.fsm.lower_target_dps - 10.0})
        elif ch == "q":
            self._running = False

    def run(self, duration_s: Optional[float] = None, interactive: bool = True) -> None:
        self.imu.start()
        if self._web is not None:
            self._web.start()

        if self.auto_enable:
            self._pending_daemon_cmds.append("ENABLE")

        is_tty = interactive and sys.stdin.isatty()
        old_term = None
        if is_tty:
            old_term = termios.tcgetattr(sys.stdin.fileno())
            tty.setcbreak(sys.stdin.fileno())
            self._print_cli_help()

        hz = float(self.cfg["ipc"]["brain_hz"])
        period = 1.0 / hz
        t_start = time.monotonic()
        prev_t = t_start
        last_print_t = 0.0
        imu_timeout_s = float(self.cfg["imu"]["timeout_s"])

        try:
            while self._running:
                t_loop = time.monotonic()
                if duration_s is not None and (t_loop - t_start) >= duration_s:
                    break
                dt = max(0.002, min(0.25, t_loop - prev_t))
                prev_t = t_loop

                # Poll non-blocking keyboard if TTY
                if is_tty and select.select([sys.stdin], [], [], 0.0)[0]:
                    ch = sys.stdin.read(1)
                    self._process_key(ch)

                # 1. Read IMU
                sample, age_s, imu_hz = self.imu.get_latest()
                imu_ok = (sample is not None) and (age_s <= imu_timeout_s)

                # 2. Drain any explicit discrete daemon commands first
                with self._lock:
                    while self._pending_daemon_cmds:
                        dc = self._pending_daemon_cmds.popleft()
                        self.ipc.send_command(dc, {"op_mode": self.op_mode, "imu_ok": 1 if imu_ok else 0})

                # 3. Calibration mode vs Normal control
                if self.cal_session.stage in ("HOLD_LOW", "WAIT_HIGH_TRIGGER", "HOLD_HIGH"):
                    if sample is not None:
                        st, _ = self.cal_session.feed(sample, motor_q_out=self.ipc.latest.q_out)
                        if st == "DONE" and self.cal_session.result is not None:
                            self.cal = self.cal_session.result
                            self.cal.save(self.cal_path)
                            self.estimator.set_calibration(self.cal)
                            self.fsm.reset()
                            self.mpc.reset()
                            self.ipc.send_command("DISABLE", {"op_mode": self.op_mode, "imu_ok": 1})
                    # Keep heartbeat alive during calibration
                    d_snap = self.ipc.send_command("CONTROL", {
                        "op_mode": self.op_mode,
                        "intent_state": "FREE",
                        "imu_ok": 1 if imu_ok else 0,
                    })
                    pose_th_deg, pose_om_dps, pose_acc_deg = 0.0, 0.0, 0.0
                    mpc_th_deg, mpc_om_dps, mpc_tau_sh, mpc_tau_g, mpc_ms = 0.0, 0.0, 0.0, 0.0, 0.0
                    intent_st, hold_deg = "FREE", 0.0
                    q_out_ref = 0.0
                else:
                    if sample is not None:
                        pose = self.estimator.update(sample, dt)
                    else:
                        pose = None

                    if pose is not None:
                        intent = self.fsm.update(pose.theta_deg, pose.omega_dps, dt)
                        th_min_rad = math.radians(self.cal.theta_min_deg)
                        th_max_rad = math.radians(self.cal.theta_max_deg)
                        mpc_out = self.mpc.solve(
                            theta_rad=pose.theta_rad,
                            omega_rad=pose.omega_rads,
                            intent_state=intent.state,
                            hold_anchor_rad=math.radians(intent.hold_anchor_deg),
                            lower_target_rads=math.radians(intent.lower_target_dps),
                            lower_extra_damping_nm=intent.lower_extra_damping_nm,
                            theta_min_rad=th_min_rad,
                            theta_max_rad=th_max_rad,
                            assist_level=self.assist_level,
                        )

                        q_out_ref = shoulder_angle_to_motor(
                            mpc_out.theta_ref_rad, th_min_rad, th_max_rad,
                            self.op_mode, self.cfg, self.cal.motor_q_low, self.cal.motor_q_high,
                        )
                        dq_out_ref = shoulder_omega_to_motor(
                            mpc_out.omega_ref_rad, th_min_rad, th_max_rad,
                            self.op_mode, self.cfg, self.cal.motor_q_low, self.cal.motor_q_high,
                        )
                        tau_out_ff = shoulder_torque_to_motor(
                            mpc_out.tau_shoulder_nm, self.op_mode, self.cfg
                        )
                        q_out_min = shoulder_angle_to_motor(
                            th_min_rad - math.radians(8.0), th_min_rad, th_max_rad,
                            self.op_mode, self.cfg, self.cal.motor_q_low, self.cal.motor_q_high,
                        )
                        q_out_max = shoulder_angle_to_motor(
                            th_max_rad + math.radians(8.0), th_min_rad, th_max_rad,
                            self.op_mode, self.cfg, self.cal.motor_q_low, self.cal.motor_q_high,
                        )
                        if q_out_min > q_out_max:
                            q_out_min, q_out_max = q_out_max, q_out_min

                        mode_cfg = self.cfg["modes"][self.op_mode]
                        pid_cfg = mode_cfg["pid"]
                        # Compliant reduced PID stiffness in HOLD so user can nudge smoothly
                        kp_scale = 0.55 if intent.state == "HOLD" else 1.0

                        d_snap = self.ipc.send_command("CONTROL", {
                            "op_mode": self.op_mode,
                            "intent_state": intent.state,
                            "q_out_ref": round(q_out_ref, 5),
                            "dq_out_ref": round(dq_out_ref, 5),
                            "tau_out_ff": round(tau_out_ff, 5),
                            "kp_pid": round(float(pid_cfg["kp"]) * kp_scale, 4),
                            "ki_pid": round(float(pid_cfg["ki"]) * kp_scale, 4),
                            "kd_pid": round(float(pid_cfg["kd"]), 4),
                            "mit_kp": 0.0,
                            "mit_kd": float(mode_cfg["mit_kd"]),
                            "ff_gain": float(mode_cfg["ff_gain"]),
                            "tau_out_max": float(mode_cfg["tau_out_max_nm"]),
                            "dq_out_max": float(mode_cfg["dq_out_max_rads"]),
                            "q_out_min": round(q_out_min, 5),
                            "q_out_max": round(q_out_max, 5),
                            "imu_ok": 1 if imu_ok else 0,
                        })

                        pose_th_deg, pose_om_dps, pose_acc_deg = pose.theta_deg, pose.omega_dps, pose.theta_acc_deg
                        mpc_th_deg = math.degrees(mpc_out.theta_ref_rad)
                        mpc_om_dps = math.degrees(mpc_out.omega_ref_rad)
                        mpc_tau_sh = mpc_out.tau_shoulder_nm
                        mpc_tau_g = mpc_out.tau_gravity_nm
                        mpc_ms = mpc_out.solve_ms
                        intent_st = intent.state
                        hold_deg = intent.hold_anchor_deg
                    else:
                        d_snap = self.ipc.send_command("CONTROL", {
                            "op_mode": self.op_mode,
                            "intent_state": "FREE",
                            "imu_ok": 0,
                        })
                        pose_th_deg, pose_om_dps, pose_acc_deg = 0.0, 0.0, 0.0
                        mpc_th_deg, mpc_om_dps, mpc_tau_sh, mpc_tau_g, mpc_ms = 0.0, 0.0, 0.0, 0.0, 0.0
                        intent_st, hold_deg, q_out_ref = "FREE", 0.0, 0.0

                # 4. Update telemetry snapshot for Web UI & CSV
                row = {
                    "t_rel_s": round(t_loop - t_start, 4),
                    "imu_hz": round(imu_hz, 2),
                    "imu_age_ms": round(age_s * 1000.0, 1),
                    "theta_deg": round(pose_th_deg, 2),
                    "theta_acc_deg": round(pose_acc_deg, 2),
                    "omega_dps": round(pose_om_dps, 2),
                    "intent_state": intent_st,
                    "hold_anchor_deg": round(hold_deg, 2),
                    "mpc_theta_ref_deg": round(mpc_th_deg, 2),
                    "mpc_omega_ref_dps": round(mpc_om_dps, 2),
                    "mpc_tau_shoulder_nm": round(mpc_tau_sh, 3),
                    "mpc_tau_gravity_nm": round(mpc_tau_g, 3),
                    "mpc_solve_ms": round(mpc_ms, 3),
                    "op_mode": self.op_mode,
                    "assist_level": round(self.assist_level, 2),
                    "lower_target_dps": round(self.fsm.lower_target_dps, 1),
                    "lower_extra_damping_nm": round(self.fsm.lower_extra_damping_nm, 2),
                    "daemon_state": d_snap.state,
                    "daemon_hz": round(d_snap.loop_hz, 1),
                    "fault_code": d_snap.fault_code,
                    "motor_q_out_rad": round(d_snap.q_out, 4),
                    "motor_dq_out_rads": round(d_snap.dq_out, 4),
                    "motor_q_ref_rad": round(q_out_ref, 4),
                    "motor_tau_cmd_nm": round(d_snap.tau_out_cmd, 4),
                    "motor_tau_meas_nm": round(d_snap.tau_out_meas, 4),
                    "motor_temp_c": d_snap.temp_c,
                    "sim_motor": bool(d_snap.sim_mode),
                    "sim_imu": self.sim_imu,
                    "cal_stage": self.cal_session.stage,
                    "cal_msg": self.cal_session.message,
                    "theta_min_deg": self.cal.theta_min_deg,
                    "theta_max_deg": self.cal.theta_max_deg,
                }
                if self.logger is not None:
                    self.logger.write(row)

                with self._lock:
                    self._latest_state = row
                    self._history["theta_deg"].append(pose_th_deg)
                    self._history["mpc_theta_ref_deg"].append(mpc_th_deg)
                    self._history["motor_q_deg"].append(math.degrees(d_snap.q_out))
                    self._history["tau_shoulder"].append(mpc_tau_sh)
                    self._history["tau_gravity"].append(mpc_tau_g)
                    self._history["tau_motor_cmd"].append(d_snap.tau_out_cmd)

                # Compact 5 Hz terminal status bar
                if t_loop - last_print_t >= 0.2:
                    last_print_t = t_loop
                    if self.cal_session.stage in ("HOLD_LOW", "WAIT_HIGH_TRIGGER", "HOLD_HIGH"):
                        line = f"\r[标定 {self.cal_session.stage}] {self.cal_session.message}   "
                    else:
                        line = (
                            f"\r[{d_snap.state:6s}|{intent_st:5s}|{self.op_mode:11s}] "
                            f"θ={pose_th_deg:5.1f}° ω={pose_om_dps:+6.1f}°/s | "
                            f"τ_sh={mpc_tau_sh:5.2f}Nm τ_m={d_snap.tau_out_cmd:+5.2f}Nm "
                            f"q_m={math.degrees(d_snap.q_out):5.1f}° | IMU={imu_hz:4.1f}Hz MPC={mpc_ms:.2f}ms   "
                        )
                    sys.stdout.write(line)
                    sys.stdout.flush()

                sleep_s = period - (time.monotonic() - t_loop)
                if sleep_s > 0:
                    time.sleep(sleep_s)
        finally:
            if old_term is not None:
                termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_term)
            print("\n[exo_brain] Disabling motor & shutting down...")
            try:
                self.ipc.send_command("DISABLE", {"op_mode": self.op_mode, "imu_ok": 0})
            except Exception:
                pass
            if self._web is not None:
                self._web.stop()
            if self.logger is not None:
                self.logger.close()
            self.imu.stop()
            self.ipc.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Shoulder Exoskeleton Upper Brain (MPC + Intent + Calibration)")
    parser.add_argument("--config", default="config/default_config.json", help="Config JSON path")
    parser.add_argument("--sim-imu", action="store_true", help="Use synthetic IMU instead of /dev/ttyAMA0")
    parser.add_argument("--mode", default="bench_track", choices=["bench_track", "bench_torque_feel", "exo_coupled"])
    parser.add_argument("--no-web", action="store_true", help="Disable LAN Web dashboard")
    parser.add_argument("--no-log", action="store_true", help="Disable CSV logging")
    parser.add_argument("--sync-motor-cal", action="store_true", help="Record motor encoder limits during calibration")
    parser.add_argument("--auto-enable", action="store_true", help="Automatically ENABLE daemon on startup (for sim)")
    parser.add_argument("--duration", type=float, default=None, help="Auto-exit after N seconds (optional)")
    parser.add_argument("--no-tty", action="store_true", help="Disable interactive keyboard listener")
    args = parser.parse_args()

    project_root = Path(__file__).resolve().parent.parent
    cfg_path = Path(args.config)
    if not cfg_path.is_absolute():
        cfg_path = project_root / cfg_path
    cfg = load_config(cfg_path)

    brain = ExoBrain(
        cfg=cfg,
        project_root=project_root,
        sim_imu=args.sim_imu,
        op_mode=args.mode,
        enable_web=not args.no_web,
        enable_log=not args.no_log,
        sync_motor_cal=args.sync_motor_cal,
        auto_enable=args.auto_enable,
    )

    def _on_sig(_sig: int, _frame: Any) -> None:
        brain._running = False

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)
    brain.run(duration_s=args.duration, interactive=not args.no_tty)


if __name__ == "__main__":
    main()
