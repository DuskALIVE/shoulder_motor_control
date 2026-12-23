"""IMU serial driver supporting both 10 Hz legacy 27-field CSV and 100 Hz compact CSV, plus SimIMU."""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np


@dataclass
class ImuSample:
    seq: int
    device_t_ms: int
    host_t: float
    acc_g: np.ndarray      # shape (3,) in g
    gyro_dps: np.ndarray   # shape (3,) in deg/s
    mag_ut: np.ndarray     # shape (3,) in uT (zeros if compact frame)
    fmt: str = "legacy27"


def parse_imu_line(line: str, host_t: Optional[float] = None) -> Optional[ImuSample]:
    """Parse either:
      1) Legacy 27-field ESP32 frame (10 Hz):
         DATA,seq,t_ms,?,?,?,?,?,?,ax_r,ay_r,az_r,gx_r,gy_r,gz_r,ax,ay,az,gx,gy,gz,mx_r,my_r,mz_r,mx,my,mz
      2) Compact 9-field fast ESP32 frame (50-100 Hz):
         IMU,seq,t_ms,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps
    """
    if host_t is None:
        host_t = time.monotonic()
    s = line.strip()
    if not s:
        return None

    if s.startswith("DATA,"):
        parts = s.split(",")
        if len(parts) != 27:
            return None
        try:
            seq = int(float(parts[1]))
            t_ms = int(float(parts[2]))
            ax, ay, az = float(parts[15]), float(parts[16]), float(parts[17])
            gx, gy, gz = float(parts[18]), float(parts[19]), float(parts[20])
            mx, my, mz = float(parts[24]), float(parts[25]), float(parts[26])
        except ValueError:
            return None
        acc = np.array([ax, ay, az], dtype=float)
        gyro = np.array([gx, gy, gz], dtype=float)
        mag = np.array([mx, my, mz], dtype=float)
        if not (np.all(np.isfinite(acc)) and np.all(np.isfinite(gyro))):
            return None
        return ImuSample(seq=seq, device_t_ms=t_ms, host_t=host_t,
                         acc_g=acc, gyro_dps=gyro, mag_ut=mag, fmt="legacy27")

    if s.startswith("IMU,"):
        parts = s.split(",")
        if len(parts) != 9:
            return None
        try:
            seq = int(float(parts[1]))
            t_ms = int(float(parts[2]))
            ax, ay, az = float(parts[3]), float(parts[4]), float(parts[5])
            gx, gy, gz = float(parts[6]), float(parts[7]), float(parts[8])
        except ValueError:
            return None
        acc = np.array([ax, ay, az], dtype=float)
        gyro = np.array([gx, gy, gz], dtype=float)
        if not (np.all(np.isfinite(acc)) and np.all(np.isfinite(gyro))):
            return None
        return ImuSample(seq=seq, device_t_ms=t_ms, host_t=host_t,
                         acc_g=acc, gyro_dps=gyro, mag_ut=np.zeros(3), fmt="compact9")

    return None


class SerialImuReader:
    """Non-blocking background reader for /dev/ttyAMA0."""

    def __init__(self, port: str = "/dev/ttyAMA0", baud: int = 115200):
        self.port = port
        self.baud = baud
        self._lock = threading.Lock()
        self._latest: Optional[ImuSample] = None
        self._prev_t: Optional[float] = None
        self._hz: float = 0.0
        self._frame_count: int = 0
        self._stop_evt = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._ser = None

    def start(self) -> None:
        import serial  # pyserial
        self._ser = serial.Serial(self.port, self.baud, timeout=0.2)
        self._ser.reset_input_buffer()
        self._stop_evt.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_evt.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._ser is not None:
            try:
                self._ser.close()
            except Exception:
                pass
            self._ser = None

    def _run(self) -> None:
        assert self._ser is not None
        while not self._stop_evt.is_set():
            try:
                raw = self._ser.readline()
            except Exception:
                time.sleep(0.01)
                continue
            if not raw:
                continue
            now = time.monotonic()
            sample = parse_imu_line(raw.decode("ascii", "replace"), host_t=now)
            if sample is not None:
                with self._lock:
                    if self._prev_t is not None and (now - self._prev_t) > 1e-4:
                        inst_hz = 1.0 / (now - self._prev_t)
                        self._hz = inst_hz if self._hz == 0.0 else (0.85 * self._hz + 0.15 * inst_hz)
                    self._prev_t = now
                    self._latest = sample
                    self._frame_count += 1

    def get_latest(self) -> Tuple[Optional[ImuSample], float, float]:
        """Returns (latest_sample, age_s, measured_hz)."""
        with self._lock:
            if self._latest is None:
                return None, 999.0, 0.0
            age = time.monotonic() - self._latest.host_t
            return self._latest, age, self._hz


class SimImuReader:
    """Synthetic IMU with realistic arbitrary mounting rotation, gyro bias, and overhead work cycle."""

    def __init__(self, hz: float = 50.0, mount_euler_deg: Tuple[float, float, float] = (20.0, -15.0, 35.0)):
        self.hz = hz
        self._bias_dps = np.array([2.1, 1.7, -0.25], dtype=float)
        self._mount_R = self._euler_to_rot(*mount_euler_deg)  # IMU body <- arm frame
        self._t0 = time.monotonic()
        self._seq = 0
        self._override_theta_deg: Optional[float] = None
        self._override_omega_dps: float = 0.0
        self._rng = np.random.default_rng(42)

    @staticmethod
    def _euler_to_rot(rx: float, ry: float, rz: float) -> np.ndarray:
        cx, sx = math.cos(math.radians(rx)), math.sin(math.radians(rx))
        cy, sy = math.cos(math.radians(ry)), math.sin(math.radians(ry))
        cz, sz = math.cos(math.radians(rz)), math.sin(math.radians(rz))
        Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
        Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
        Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
        return Rz @ Ry @ Rx

    def start(self) -> None:
        self._t0 = time.monotonic()

    def stop(self) -> None:
        pass

    def set_manual_pose(self, theta_deg: Optional[float], omega_dps: float = 0.0) -> None:
        """Override simulated arm angle (pass None to resume automatic overhead work cycle)."""
        self._override_theta_deg = theta_deg
        self._override_omega_dps = omega_dps

    def _profile(self, t: float) -> Tuple[float, float]:
        """Repeating 16-second overhead work cycle:
          0-2s:  hang at 5 deg (FREE)
          2-5s:  lift smoothly to 115 deg (LIFT)
          5-9s:  hold at 115 deg with tiny +-1.2 deg hand tremor (HOLD)
          9-11.5s: lower smoothly at ~45 deg/s back to 5 deg (LOWER -> FREE)
          11.5-16s: rest at 5 deg (FREE)
        """
        tc = t % 16.0
        if tc < 2.0:
            return 5.0, 0.0
        if tc < 5.0:
            s = (tc - 2.0) / 3.0
            # smoothstep
            th = 5.0 + 110.0 * (3 * s * s - 2 * s * s * s)
            om = 110.0 * (6 * s - 6 * s * s) / 3.0
            return th, om
        if tc < 9.0:
            tremor = 1.2 * math.sin(2.0 * math.pi * 1.2 * (tc - 5.0))
            tremor_d = 1.2 * 2.0 * math.pi * 1.2 * math.cos(2.0 * math.pi * 1.2 * (tc - 5.0))
            return 115.0 + tremor, tremor_d * 0.25
        if tc < 11.5:
            s = (tc - 9.0) / 2.5
            th = 115.0 - 110.0 * (3 * s * s - 2 * s * s * s)
            om = -110.0 * (6 * s - 6 * s * s) / 2.5
            return th, om
        return 5.0, 0.0

    def sample_at_angle(self, theta_deg: float, omega_dps: float, add_noise: bool = True) -> ImuSample:
        """Generate a physically consistent IMU frame for arm flexion (theta_deg, omega_dps)."""
        th = math.radians(theta_deg)
        # Arm rotates by +th about arm +X; gravity in world is (0, 0, -1)
        # In arm frame: g_arm = R_x(-th) @ [0, 0, -1] = [0, -sin(th), -cos(th)]
        g_arm = np.array([0.0, -math.sin(th), -math.cos(th)], dtype=float)
        w_arm = np.array([omega_dps, 0.0, 0.0], dtype=float)

        acc_b = self._mount_R @ g_arm
        gyro_b = self._mount_R @ w_arm + self._bias_dps
        if add_noise:
            acc_b = acc_b + self._rng.normal(0.0, 0.004, size=3)
            gyro_b = gyro_b + self._rng.normal(0.0, 0.15, size=3)

        self._seq += 1
        now = time.monotonic()
        return ImuSample(
            seq=self._seq,
            device_t_ms=int((now - self._t0) * 1000),
            host_t=now,
            acc_g=acc_b,
            gyro_dps=gyro_b,
            mag_ut=np.zeros(3),
            fmt="sim",
        )

    def get_latest(self) -> Tuple[Optional[ImuSample], float, float]:
        if self._override_theta_deg is not None:
            th, om = self._override_theta_deg, self._override_omega_dps
        else:
            th, om = self._profile(time.monotonic() - self._t0)
        return self.sample_at_angle(th, om), 0.0, self.hz
