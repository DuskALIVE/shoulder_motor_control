#!/usr/bin/env bash
set -euo pipefail

# SAFE STAGE-1 FIRST TEST ON RASPBERRY PI:
# Real IMU (/dev/ttyAMA0) + Simulated C++ 200 Hz Motor (--sim) + Web UI (:8080)
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DAEMON="$ROOT/daemon_cpp/build/exo_motor_daemon"

"$DAEMON" --sim --udp-port 9101 --hz 200 &
DAEMON_PID=$!
trap 'kill $DAEMON_PID 2>/dev/null || true' EXIT
sleep 0.6

cd "$ROOT"
python3 -m brain_py.main --mode bench_track "$@"
