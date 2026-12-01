#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/.."

PIDS=()

cleanup() {
  echo "[dock-all] stopping..."
  for pid in "${PIDS[@]:-}"; do
    kill "$pid" >/dev/null 2>&1 || true
  done
}
trap cleanup EXIT INT TERM

./scripts/run_bridge_dock.sh &
PIDS+=("$!")

sleep 1

./scripts/run_dock_cpp_real.sh "$@" &
PIDS+=("$!")

wait -n
