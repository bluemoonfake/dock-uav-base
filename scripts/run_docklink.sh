#!/usr/bin/env bash
set -euo pipefail

usage() {
  echo "Usage: $0 dock [--local|--bridge-only] [ROS launch arguments]"
  echo "       $0 uav [--local|--bridge-only] [DOCK_IP]"
}

case ${1:-} in
  -h|--help) usage; exit 0 ;;
  dock|uav) role=$1; shift ;;
  *) usage >&2; exit 2 ;;
esac

mode=all
case ${1:-} in
  --local|--bridge-only) mode=${1#--}; shift ;;
esac

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
if [[ $mode == local ]]; then
  # shellcheck source=scripts/common_env.sh
  source scripts/common_env.sh
else
  # Preserve the configured DDS middleware when using the Zenoh bridge.
  # shellcheck source=scripts/common_env.sh
  USE_RMW_ZENOH=0 source scripts/common_env.sh
fi

launch=(ros2 launch "docklink_${role}_cpp" "$role.launch.py")
bridge=(zenoh-bridge-ros2dds -c "config/zenoh/${role}_ros2dds_bridge.json5")
if [[ $role == dock ]]; then
  launch+=("$@")
else
  dock_ip=${1:-${DOCK_NETBIRD_IP:-100.87.209.105}}
  bridge+=(-e "tcp/$dock_ip:7447")
fi

if [[ $mode == local ]]; then
  if [[ $role == dock ]]; then
    if command -v systemctl >/dev/null && ! systemctl is-active --quiet gpsd; then
      echo '[dock][WARN] gpsd service is not active' >&2
    fi
    if command -v ss >/dev/null && ! ss -ltn | grep -q ':2947'; then
      echo '[dock][WARN] gpsd TCP port 2947 not found' >&2
    fi
  else
    topics=$(timeout 3s ros2 topic list) || topics=
    for topic in /fmu/out/vehicle_global_position /fmu/out/input_rc; do
      if ! grep -Fxq "$topic" <<< "$topics"; then
        echo "[uav][WARN] Missing $topic" >&2
      fi
    done
  fi
  exec "${launch[@]}"
fi

if ! command -v zenoh-bridge-ros2dds >/dev/null; then
  echo "[$role-bridge][ERROR] Install zenoh-bridge-ros2dds first." >&2
  exit 1
fi

if [[ $mode == bridge-only ]]; then
  exec "${bridge[@]}"
fi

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

"${bridge[@]}" &
pids+=("$!")
sleep 1
"${launch[@]}" &
pids+=("$!")
wait -n
