#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "Usage: $0 [--dock-only|--uav-only]"
}

mode=${1:-both}
if (( $# > 1 )); then
  usage >&2
  exit 2
fi
case "$mode" in
  --help|-h) usage; exit 0 ;;
  both|--dock-only|--uav-only) ;;
  *) usage >&2; exit 2 ;;
esac

# shellcheck source=scripts/common_env.sh
source "$(dirname -- "${BASH_SOURCE[0]}")/common_env.sh"

pids=()
cleanup() {
  local pid
  for pid in "${pids[@]}"; do
    kill "$pid" 2>/dev/null || :
  done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

if [[ $mode != --dock-only ]]; then
  echo '[test] Start PX4 SITL and MicroXRCEAgent before testing UAV GPS.'
  topics=$(timeout 5s ros2 topic list) || topics=
  if ! grep -Fxq '/fmu/out/vehicle_global_position' <<< "$topics"; then
    echo '[test][WARN] PX4 global position topic not found.'
  fi
fi

if [[ $mode != --uav-only ]]; then
  ros2 launch docklink_dock_cpp dock.launch.py gnss_backend:=fake &
  pids+=("$!")
fi
if [[ $mode != --dock-only ]]; then
  ros2 launch docklink_uav_cpp uav.launch.py &
  pids+=("$!")
fi

sleep 3

if [[ $mode != --uav-only ]]; then
  timeout 5s ros2 topic echo /dock/dock_01/gps --once || echo '[FAIL] No /dock/dock_01/gps'
  timeout 5s ros2 topic echo /dock/dock_01/status --once || echo '[FAIL] No /dock/dock_01/status'
fi
if [[ $mode == both ]]; then
  timeout 5s ros2 topic echo /target/gnss --once || echo '[FAIL] No /target/gnss'
fi
if [[ $mode != --dock-only ]]; then
  timeout 5s ros2 topic echo /uav/uav_01/status --once || echo '[FAIL] No /uav/uav_01/status'
  timeout 5s ros2 topic echo /uav/uav_01/gps --once || echo '[WARN] No /uav/uav_01/gps'
  timeout 5s ros2 service call /uav/uav_01/set_status docklink_interfaces/srv/SetLinkStatus '{"status": 20, "reason": "test_approaching"}' || true
  timeout 5s ros2 topic echo /uav/uav_01/status --once || true
  timeout 5s ros2 service call /uav/uav_01/set_status docklink_interfaces/srv/SetLinkStatus '{"status": 22, "reason": "test_wanna_takeoff"}' || true
  timeout 5s ros2 topic echo /uav/uav_01/status --once || true
fi
if [[ $mode == both ]]; then
  timeout 5s ros2 service call /dock/dock_01/set_status docklink_interfaces/srv/SetLinkStatus '{"status": 12, "reason": "test_contacted"}' || true
  timeout 5s ros2 topic echo /dock/dock_01/status --once || true
fi

echo '[test] Done. Press Ctrl+C to stop nodes.'
wait -n
