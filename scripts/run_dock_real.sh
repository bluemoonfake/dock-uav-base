#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/common_env.sh"

echo "[dock] Checking gpsd..."

if command -v systemctl >/dev/null 2>&1; then
  if systemctl is-active --quiet gpsd; then
    echo "[dock] gpsd service is active"
  else
    echo "[dock][WARN] gpsd service is not active"
    echo "[dock][WARN] Try: sudo systemctl restart gpsd"
  fi
fi

if command -v ss >/dev/null 2>&1; then
  if ss -ltn | grep -q ':2947'; then
    echo "[dock] gpsd TCP port 2947 is listening"
  else
    echo "[dock][WARN] gpsd TCP port 2947 not found"
  fi
fi

echo "[dock] Starting Dock real nodes:"
echo "       - configured GNSS backend"
echo "       - dock_core_node"
echo ""

exec ros2 launch docklink_dock_cpp dock.launch.py "$@"
