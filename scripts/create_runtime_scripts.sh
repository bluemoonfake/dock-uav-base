#!/usr/bin/env bash
set -euo pipefail

WS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SCRIPT_DIR="$WS_DIR/scripts"

mkdir -p "$SCRIPT_DIR"

# ============================================================
# common_env.sh
# ============================================================

cat > "$SCRIPT_DIR/common_env.sh" <<'EOF'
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
#   USE_RMW_ZENOH=1 ./scripts/run_dock_real.sh
if [ "${USE_RMW_ZENOH:-0}" = "1" ]; then
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_zenoh_cpp}"
fi

echo "[env] WS_DIR=$WS_DIR"
echo "[env] ROS_DOMAIN_ID=$ROS_DOMAIN_ID"
echo "[env] ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE"
echo "[env] RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-default}"
EOF

# ============================================================
# run_dock_real.sh
# ============================================================

cat > "$SCRIPT_DIR/run_dock_real.sh" <<'EOF'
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
EOF

# ============================================================
# run_uav_real.sh
# ============================================================

cat > "$SCRIPT_DIR/run_uav_real.sh" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/common_env.sh"

echo "[uav] Checking PX4 ROS 2 topics..."
echo "[uav] If topics are missing, check MicroXRCEAgent and PX4."

if timeout 3s ros2 topic list | grep -q '/fmu/out/vehicle_global_position'; then
  echo "[uav] Found /fmu/out/vehicle_global_position"
else
  echo "[uav][WARN] Missing /fmu/out/vehicle_global_position"
fi

if timeout 3s ros2 topic list | grep -q '/fmu/out/input_rc'; then
  echo "[uav] Found /fmu/out/input_rc"
else
  echo "[uav][WARN] Missing /fmu/out/input_rc"
fi

echo "[uav] Starting UAV real node:"
echo "      - uav_core_node"
echo ""

exec ros2 launch docklink_uav_cpp uav.launch.py
EOF

# ============================================================
# test_single_machine_sitl.sh
# ============================================================

cat > "$SCRIPT_DIR/test_single_machine_sitl.sh" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/common_env.sh"

PIDS=()

cleanup() {
  echo ""
  echo "[test] Cleaning up..."
  for pid in "${PIDS[@]:-}"; do
    if kill -0 "$pid" >/dev/null 2>&1; then
      kill "$pid" >/dev/null 2>&1 || true
    fi
  done
}
trap cleanup EXIT INT TERM

echo "[test] This test assumes PX4 SITL gz_x500 + MicroXRCEAgent are already running."
echo "[test] Example:"
echo "       Terminal 1: cd ~/PX4-Autopilot && make px4_sitl gz_x500"
echo "       Terminal 2: MicroXRCEAgent udp4 -p 8888"
echo ""

echo "[test] Checking PX4 topics..."
timeout 5s ros2 topic list | grep '/fmu/out' || true
echo ""

if timeout 3s ros2 topic list | grep -q '/fmu/out/vehicle_global_position'; then
  echo "[test] OK: /fmu/out/vehicle_global_position exists"
else
  echo "[test][WARN] PX4 global position topic not found."
  echo "[test][WARN] UAV GPS may not publish, but Dock fake GPS/status can still be tested."
fi

echo ""
echo "[test] Starting Dock Core and fake GNSS."
ros2 launch docklink_dock_cpp dock.launch.py gnss_backend:=fake &
PIDS+=("$!")

sleep 1

echo "[test] Starting uav_core_node."
ros2 launch docklink_uav_cpp uav.launch.py &
PIDS+=("$!")

sleep 3

echo ""
echo "==================== TEST 1: Dock GPS output ===================="
timeout 5s ros2 topic echo /dock/dock_01/gps --once || echo "[FAIL] No /dock/dock_01/gps"

echo ""
echo "==================== TEST 2: Dock status ===================="
timeout 5s ros2 topic echo /dock/dock_01/status --once || echo "[FAIL] No /dock/dock_01/status"

echo ""
echo "==================== TEST 3: UAV status sees Dock peer ===================="
timeout 5s ros2 topic echo /uav/uav_01/status --once || echo "[FAIL] No /uav/uav_01/status"

echo ""
echo "==================== TEST 4: UAV GPS from PX4 ===================="
timeout 5s ros2 topic echo /uav/uav_01/gps --once || echo "[WARN] No /uav/uav_01/gps. Check PX4 SITL + MicroXRCEAgent."

echo ""
echo "==================== TEST 5: Set UAV approaching by service ===================="
timeout 5s ros2 service call /uav/uav_01/set_status docklink_interfaces/srv/SetLinkStatus "{status: 20, reason: 'test_approaching'}" || true
sleep 1
timeout 5s ros2 topic echo /uav/uav_01/status --once || true

echo ""
echo "==================== TEST 6: Set UAV wanna_takeoff by service ===================="
timeout 5s ros2 service call /uav/uav_01/set_status docklink_interfaces/srv/SetLinkStatus "{status: 22, reason: 'test_wanna_takeoff'}" || true
sleep 1
timeout 5s ros2 topic echo /uav/uav_01/status --once || true

echo ""
echo "==================== TEST 7: Set Dock contacted ===================="
timeout 5s ros2 service call /dock/dock_01/set_status docklink_interfaces/srv/SetLinkStatus "{status: 12, reason: 'test_contacted'}" || true
sleep 1
timeout 5s ros2 topic echo /dock/dock_01/status --once || true

echo ""
echo "[test] Done. Press Ctrl+C to stop nodes, or wait here."
while true; do
  sleep 1
done
EOF

# ============================================================
# test_dock_only_fake_gps.sh
# ============================================================

cat > "$SCRIPT_DIR/test_dock_only_fake_gps.sh" <<'EOF'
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
EOF

# ============================================================
# test_uav_only_sitl.sh
# ============================================================

cat > "$SCRIPT_DIR/test_uav_only_sitl.sh" <<'EOF'
#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/common_env.sh"

PIDS=()

cleanup() {
  echo ""
  echo "[uav-test] Cleaning up..."
  for pid in "${PIDS[@]:-}"; do
    if kill -0 "$pid" >/dev/null 2>&1; then
      kill "$pid" >/dev/null 2>&1 || true
    fi
  done
}
trap cleanup EXIT INT TERM

echo "[uav-test] This test assumes PX4 SITL + MicroXRCEAgent are running."
echo "[uav-test] Checking PX4 topics..."
timeout 5s ros2 topic list | grep '/fmu/out' || true

echo ""
echo "[uav-test] Starting uav_core_node..."
ros2 launch docklink_uav_cpp uav.launch.py &
PIDS+=("$!")

sleep 3

echo ""
echo "==================== UAV GPS ===================="
timeout 5s ros2 topic echo /uav/uav_01/gps --once || echo "[WARN] No UAV GPS. Check PX4 /fmu/out/vehicle_global_position."

echo ""
echo "==================== UAV Status ===================="
timeout 5s ros2 topic echo /uav/uav_01/status --once || true

echo ""
echo "==================== Set UAV approaching ===================="
timeout 5s ros2 service call /uav/uav_01/set_status docklink_interfaces/srv/SetLinkStatus "{status: 20, reason: 'test_approaching'}" || true
sleep 1
timeout 5s ros2 topic echo /uav/uav_01/status --once || true

echo ""
echo "==================== Set UAV wanna_takeoff ===================="
timeout 5s ros2 service call /uav/uav_01/set_status docklink_interfaces/srv/SetLinkStatus "{status: 22, reason: 'test_wanna_takeoff'}" || true
sleep 1
timeout 5s ros2 topic echo /uav/uav_01/status --once || true

echo ""
echo "[uav-test] Press Ctrl+C to stop."
while true; do
  sleep 1
done
EOF

chmod +x "$SCRIPT_DIR/"*.sh

echo ""
echo "Created runtime/test scripts:"
echo "  $SCRIPT_DIR/common_env.sh"
echo "  $SCRIPT_DIR/run_dock_real.sh"
echo "  $SCRIPT_DIR/run_uav_real.sh"
echo "  $SCRIPT_DIR/test_single_machine_sitl.sh"
echo "  $SCRIPT_DIR/test_dock_only_fake_gps.sh"
echo "  $SCRIPT_DIR/test_uav_only_sitl.sh"
echo ""
echo "Next:"
echo "  ./scripts/test_dock_only_fake_gps.sh"
echo "  ./scripts/test_uav_only_sitl.sh"
echo "  ./scripts/test_single_machine_sitl.sh"
echo "  ./scripts/run_dock_real.sh"
echo "  ./scripts/run_uav_real.sh"
