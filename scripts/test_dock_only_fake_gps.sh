#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/common_env.sh"

PIDS=()

cleanup() {
  echo ""
  echo "[dock-test] Cleaning up..."
  for pid in "${PIDS[@]:-}"; do
    if kill -0 "$pid" >/dev/null 2>&1; then
      kill "$pid" >/dev/null 2>&1 || true
    fi
  done
}
trap cleanup EXIT INT TERM

echo "[dock-test] Starting Dock Core and fake GNSS..."
ros2 launch docklink_dock_cpp dock.launch.py gnss_backend:=fake &
PIDS+=("$!")

sleep 2

echo ""
echo "==================== Dock GPS ===================="
timeout 5s ros2 topic echo /dock/dock_01/gps --once || true

echo ""
echo "==================== Dock Status ===================="
timeout 5s ros2 topic echo /dock/dock_01/status --once || true

echo ""
echo "[dock-test] Expected:"
echo "  /dock/dock_01/status.status = 11"
echo "  /dock/dock_01/status.gps_ok = true"
echo "  /dock/dock_01/status.reason = gps_ready"
echo ""
echo "[dock-test] Press Ctrl+C to stop."
while true; do
  sleep 1
done
