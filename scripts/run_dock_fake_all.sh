#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."

PIDS=()

cleanup() {
  echo "[dock-fake-all] stopping..."
  for pid in "${PIDS[@]:-}"; do
    kill "$pid" >/dev/null 2>&1 || true
  done
}
trap cleanup EXIT INT TERM

source scripts/common_runtime_env.sh

echo "[dock-fake-all] starting Zenoh bridge..."
./scripts/run_bridge_dock.sh &
PIDS+=("$!")

sleep 1

echo "[dock-fake-all] starting Dock Core and fake GNSS..."
ros2 launch docklink_dock_cpp dock.launch.py gnss_backend:=fake &
PIDS+=("$!")

echo "[dock-fake-all] running."
echo "[dock-fake-all] check with:"
echo "  ros2 topic echo /dock/dock_01/status --once"
echo "  ros2 topic echo /dock/dock_01/gps --once"

wait -n
