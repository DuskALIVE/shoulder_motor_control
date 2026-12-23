#!/usr/bin/env bash
set -euo pipefail

# Sync local exo_control/ to Raspberry Pi and build C++ daemon with Unitree SDK.
PI_USER="${PI_USER:-appendix41}"
PI_HOST="${PI_HOST:-192.168.43.211}"
PI_KEY="${PI_KEY:-$HOME/.ssh/id_ed25519}"
LOCAL_DIR="$(cd "$(dirname "$0")/.." && pwd)"

echo "[sync] Syncing $LOCAL_DIR -> ${PI_USER}@${PI_HOST}:~/exo_control ..."
rsync -avz --delete \
  --exclude 'build/' \
  --exclude '__pycache__/' \
  --exclude 'logs/' \
  --exclude '.pytest_cache/' \
  -e "ssh -i $PI_KEY" \
  "$LOCAL_DIR/" "${PI_USER}@${PI_HOST}:~/exo_control/"

echo "[sync] Building C++ 200 Hz motor+PID daemon on Raspberry Pi..."
ssh -i "$PI_KEY" "${PI_USER}@${PI_HOST}" '
  mkdir -p ~/exo_control/daemon_cpp/build &&
  cd ~/exo_control/daemon_cpp/build &&
  cmake .. -DUNITREE_SDK_DIR="$HOME/unitree_actuator_sdk-main" &&
  make -j4
'
echo "[sync] Build complete!"
