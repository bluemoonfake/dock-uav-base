#!/usr/bin/env bash
set -euo pipefail

# Find the workspace relative to scripts/common_env.sh.
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"

# ROS 2 Jazzy's setup files may reference variables that are unset when
# nounset is enabled, so temporarily disable it while loading the environment.
set +u
source /opt/ros/jazzy/setup.bash
if [ -f "$WS_DIR/install/setup.bash" ]; then
  source "$WS_DIR/install/setup.bash"
else
  echo "[WARN] $WS_DIR/install/setup.bash not found. Run colcon build first."
fi
set -u

# Use the DockLink ROS domain.
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"

# Use LOCALHOST discovery when bridging through Zenoh or rmw_zenoh.
# Set the discovery range to SUBNET before starting to use DDS directly over the LAN.
export ROS_AUTOMATIC_DISCOVERY_RANGE="${ROS_AUTOMATIC_DISCOVERY_RANGE:-LOCALHOST}"

# Clear the legacy localhost-only setting.
unset ROS_LOCALHOST_ONLY

# To use rmw_zenoh_cpp directly, run the command below.
#   USE_RMW_ZENOH=1 ./scripts/run_docklink.sh dock --local
if [ "${USE_RMW_ZENOH:-0}" = "1" ]; then
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_zenoh_cpp}"
fi

echo "[env] WS_DIR=$WS_DIR"
echo "[env] ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "[env] ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
echo "[env] RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-default}"
