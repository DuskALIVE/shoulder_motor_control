"""Non-blocking UDP IPC client talking to the 200 Hz C++ exo_motor_daemon."""

from __future__ import annotations

import json
import socket
import time
from dataclasses import dataclass
from typing import Any, Dict, Optional


@dataclass
class DaemonSnapshot:
    seq: int = 0
    daemon_ms: int = 0
    loop_hz: float = 0.0
    state: str = "DISCONNECTED"
    fault_code: str = "NONE"
    op_mode: str = "bench_track"
    sim_mode: int = 1
    gear_ratio: float = 6.33
    q_zero_rotor: float = 0.0
    q_out: float = 0.0
    dq_out: float = 0.0
    tau_out_meas: float = 0.0
    tau_out_cmd: float = 0.0
    temp_c: int = 0
    merror: int = 0
    comm_ok: int = 0
    connected: bool = False
    rx_host_t: float = 0.0


class DaemonIpcClient:
    def __init__(self, host: str = "127.0.0.1", port: int = 9101):
        self.addr = (host, port)
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.settimeout(0.015)
        self._seq = 0
        self.latest = DaemonSnapshot()

    def close(self) -> None:
        try:
            self._sock.close()
        except Exception:
            pass

    def send_command(self, cmd: str, payload: Optional[Dict[str, Any]] = None) -> DaemonSnapshot:
        self._seq += 1
        pkt: Dict[str, Any] = {
            "seq": self._seq,
            "t_ms": int(time.monotonic() * 1000),
            "cmd": cmd,
        }
        if payload:
            pkt.update(payload)

        raw = json.dumps(pkt, separators=(",", ":")).encode("utf-8")
        timeout = 0.8 if cmd in ("RESET_FAULT", "ZERO_MOTOR") else 0.015
        self._sock.settimeout(timeout)
        try:
            # Drain any stale queued datagrams before sending
            self._sock.setblocking(False)
            while True:
                try:
                    self._sock.recvfrom(2048)
                except BlockingIOError:
                    break
            self._sock.settimeout(timeout)
            self._sock.sendto(raw, self.addr)
            resp, _ = self._sock.recvfrom(2048)
            d = json.loads(resp.decode("utf-8"))
            self.latest = DaemonSnapshot(
                seq=int(d.get("seq", 0)),
                daemon_ms=int(d.get("daemon_ms", 0)),
                loop_hz=float(d.get("loop_hz", 0.0)),
                state=str(d.get("state", "UNKNOWN")),
                fault_code=str(d.get("fault_code", "NONE")),
                op_mode=str(d.get("op_mode", "bench_track")),
                sim_mode=int(d.get("sim_mode", 1)),
                gear_ratio=float(d.get("gear_ratio", 6.33)),
                q_zero_rotor=float(d.get("q_zero_rotor", 0.0)),
                q_out=float(d.get("q_out", 0.0)),
                dq_out=float(d.get("dq_out", 0.0)),
                tau_out_meas=float(d.get("tau_out_meas", 0.0)),
                tau_out_cmd=float(d.get("tau_out_cmd", 0.0)),
                temp_c=int(d.get("temp_c", 0)),
                merror=int(d.get("merror", 0)),
                comm_ok=int(d.get("comm_ok", 0)),
                connected=True,
                rx_host_t=time.monotonic(),
            )
        except (socket.timeout, OSError, ValueError):
            # Mark disconnected if stale > 0.4 s
            if time.monotonic() - self.latest.rx_host_t > 0.4:
                self.latest.connected = False
                self.latest.state = "DISCONNECTED"
        return self.latest
