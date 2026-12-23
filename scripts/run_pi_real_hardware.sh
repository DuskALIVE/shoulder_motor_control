#!/usr/bin/env bash
set -euo pipefail

# REAL HARDWARE RUN ON RASPBERRY PI:
# Real Unitree GO-M8010-6 (/dev/ttyUSB0) + Real IMU (/dev/ttyAMA0) + Web UI (:8080)
# Starts in READY (zero torque) until operator explicitly presses 'e' or clicks Enable.
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DAEMON="$ROOT/daemon_cpp/build/exo_motor_daemon"

echo "================================================================"
echo "  SAFETY CHECK BEFORE POWERED MOTOR RUN:"
echo "  1. 宇树 GO-M8010-6 机械固定牢靠，转动范围内无人员/线束干涉"
echo "  2. 24V 电源开关/急停在手边（软件急停不能替代断电急停）"
echo "  3. 启动后电机默认处于 READY 零力矩待机，按 e 或网页按钮才使能"
echo "================================================================"
read -r -p "确认以上安全条件后按 Enter 继续 (Ctrl+C 取消)..."

"$DAEMON" --port /dev/ttyUSB0 --id 0 --udp-port 9101 --hz 200 &
DAEMON_PID=$!
trap 'kill $DAEMON_PID 2>/dev/null || true' EXIT
sleep 0.8

cd "$ROOT"
python3 -m brain_py.main --mode bench_track "$@"
