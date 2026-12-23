#!/usr/bin/env bash
set -euo pipefail

# Compile and upload IMU_100Hz_Fast to ESP32 on Raspberry Pi using ~/bin/arduino-cli.
# Usage:
#   ./flash_esp32.sh                # compile only (safe dry run)
#   ./flash_esp32.sh /dev/ttyUSB1   # compile + upload to ESP32 USB port

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
SKETCH_DIR="$SCRIPT_DIR/IMU_100Hz_Fast"
SRC_DRV="$HOME/code/9DOF_Demo_v2/9DOF_Demo"
CLI="${ARDUINO_CLI:-$HOME/bin/arduino-cli}"
FQBN="esp32:esp32:esp32"

for f in QMI8658.h QMI8658.cpp QMI8658reg.h; do
  if [ ! -f "$SKETCH_DIR/$f" ]; then
    cp "$SRC_DRV/$f" "$SKETCH_DIR/$f"
  fi
done

echo "[flash_esp32] Compiling $SKETCH_DIR ..."
"$CLI" compile --fqbn "$FQBN" "$SKETCH_DIR"

if [ $# -ge 1 ]; then
  PORT="$1"
  echo "[flash_esp32] Uploading to $PORT ..."
  "$CLI" upload -p "$PORT" --fqbn "$FQBN" "$SKETCH_DIR"
  echo "[flash_esp32] Done! Reconnect ESP32 UART to Pi /dev/ttyAMA0 if needed."
else
  echo "[flash_esp32] Compile-only succeeded. Pass USB port (e.g. /dev/ttyUSB1) to upload."
fi
