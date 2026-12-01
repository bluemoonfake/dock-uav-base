# DockLink Hardware Experiment

DockLink exchanges GNSS measurements and status between a physical Dock and a PX4 UAV over ROS 2 Jazzy and Zenoh. The Dock's u-blox F9P feeds GPSD. The UBX backend publishes one `LinkGps` v2 sample per GNSS measurement epoch, including position, NED velocity, UTC measurement time, RTK status, and covariance when available.

## Build

Use Ubuntu 24.04, ROS 2 Jazzy, rosdep, and colcon. Both hosts need matching DockLink interfaces and `zenoh-bridge-ros2dds`. The UAV uses compatible PX4 1.17 firmware, its existing MicroXRCEAgent, and the `px4_msgs` submodule pinned to v1.17.0.

```bash
git clone --branch experiment --recurse-submodules https://github.com/bluemoonfake/dock-uav-base.git
cd dock-uav-base
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

For an existing checkout, use `git switch experiment` and `git submodule update --init --recursive` before building.

## Run on the Dock and UAV

Confirm the UAV can reach the Dock over NetBird or direct IP. The shipped Zenoh configuration uses ROS domain `42` and the Dock listens on TCP `7447`. Start PX4 and its MicroXRCEAgent on the UAV, and GPSD on the Dock.

For synchronized GNSS, confirm GPSD forwards F9P `NAV-PVT` frames. Install `python3-venv` on the Dock and create the environment as the account that runs DockLink.

```bash
/usr/bin/python3 -m venv --system-site-packages ~/.local/share/docklink/gnss
~/.local/share/docklink/gnss/bin/python -m pip install -r src/docklink_dock_cpp/config/ubx-requirements.txt
```

In [dock.yaml](src/docklink_dock_cpp/config/dock.yaml), set `gnss_backend: ubx`. Verify UTC clock synchronization between the Dock and UAV, then set `gnss_clocks_synchronized: true` in [uav.yaml](src/docklink_uav_cpp/config/uav.yaml). Apply the settings to the running installation or rebuild after editing the files.

```bash
# On the Dock
./scripts/run_dock_all.sh

# On the UAV, set DOCK_IP to the Dock's reachable IP.
./scripts/run_uav_all.sh "$DOCK_IP"
```

## Verify GNSS on the UAV

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_LOCALHOST_ONLY
ros2 topic echo /target/gnss --once --qos-reliability best_effort
```

Check `interface_version: 2`, `timestamp_valid`, `measurement_age_valid`, `measurement_fresh`, `position_valid`, `horizontal_velocity_valid`, and `vertical_velocity_valid` before feeding the sample to the EKF. `/target/gnss` carries both position and velocity. `/target/gps` remains available for `NavSatFix` consumers.

## Deploy over SSH

Follow the [systemd setup](autostart_systemd.md) on both hosts. Set `DOCK_SSH` and `UAV_SSH` to the service accounts' SSH destinations and `RELEASE` to a new release ID. For an existing pair, the command below stages synchronized UBX after the raw feed and clock checks above. The `-` selects the bundled `px4_msgs` submodule.

```bash
./scripts/deploy_docklink.sh stage "$DOCK_SSH" "$UAV_SSH" "$RELEASE" - ubx true
./scripts/deploy_docklink.sh activate "$DOCK_SSH" "$UAV_SSH" "$RELEASE"
# Restore the previous pair when needed.
./scripts/deploy_docklink.sh rollback "$DOCK_SSH" "$UAV_SSH" "$RELEASE"
```

`activate` checks that a `LinkGps` v2 sample reaches the UAV. Use the sample checks above to confirm time and velocity validity.

For a single-machine simulation, see the [sitl branch](https://github.com/bluemoonfake/dock-uav-base/tree/sitl).

License Apache-2.0.
