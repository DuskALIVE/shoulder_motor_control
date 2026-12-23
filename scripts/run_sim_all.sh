#!/usr/bin/env bash
set -euo pipefail

# Run full closed-loop simulation (C++ 200 Hz SIM daemon + Python 50 Hz SIM IMU & MPC + Web UI :8080)
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DAEMON="$ROOT/daemon_cpp/build/exo_motor_daemon"

if [ ! -x "$DAEMON" ]; then
  echo "[run_sim_all] Building daemon_cpp first..."
  mkdir -p "$ROOT/daemon_cpp/build"
  (cd "$ROOT/daemon_cpp/build" && cmake .. && make -j4)
fi

"$DAEMON" --sim --udp-port 9101 --hz 200 &
DAEMON_PID=$!
trap 'kill $DAEMON_PID 2>/dev/null || true' EXIT
sleep 0.6

cd "$ROOT"
python3 -m brain_py.main --sim-imu --auto-enable "$@"
