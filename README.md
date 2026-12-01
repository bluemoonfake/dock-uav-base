# DockLink

DockLink exchanges GNSS measurements and status between a dock and a UAV using ROS 2 Jazzy and Zenoh over IP or NetBird. The UBX backend reads the GPSD raw stream and publishes one `LinkGps` v2 message per F9P measurement epoch. Each message carries position, NED velocity, the original timestamp, RTK status, and covariance when available.

## Build

Use Ubuntu 24.04, ROS 2 Jazzy, and colcon. The UAV build requires `px4_msgs` matching the PX4 version. The dock uses GPSD with the F9P. Both hosts need `zenoh-bridge-ros2dds` for network operation.

```bash
source /opt/ros/jazzy/setup.bash
# Source the px4_msgs workspace if it is in a separate underlay.
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

## Test

```bash
./scripts/test_dock_only_fake_gps.sh
# Run after starting PX4 SITL and MicroXRCEAgent.
./scripts/test_single_machine_sitl.sh
```

## Run on the Dock and UAV

```bash
# On the dock
./scripts/run_dock_all.sh

# On the UAV, use the dock's actual IP address.
./scripts/run_uav_all.sh 100.x.y.z
```

Both hosts must use the same `LinkGps` v2 build. The dock uses `gpsd` by default. To enable UBX, confirm GPSD forwards the F9P's `NAV-PVT` frames, install `python3-venv` and the dependencies below, then set `gnss_backend: ubx` in [dock.yaml](src/docklink_dock_cpp/config/dock.yaml). After verifying clock synchronization between the two hosts, enable `gnss_clocks_synchronized` in [uav.yaml](src/docklink_uav_cpp/config/uav.yaml).

```bash
/usr/bin/python3 -m venv --system-site-packages ~/.local/share/docklink/gnss
~/.local/share/docklink/gnss/bin/pip install -r src/docklink_dock_cpp/config/ubx-requirements.txt
```

| UAV topic | Data |
| --- | --- |
| `/target/gnss` | Synchronized position and velocity in `LinkGps` v2 for the EKF |
| `/target/velocity` | Fresh 3D ENU velocity with covariance when available |
| `/target/gps` | Compatibility `NavSatFix` with WGS84 ellipsoid height |

```bash
ros2 topic echo /target/gnss --once --qos-reliability best_effort
```

## Deploy over SSH

Use the [deployment tool](scripts/deploy_docklink.sh) with the [existing systemd services](autostart_systemd.md). Set the variables below to the two SSH destinations, the release ID, and the path to the PX4 underlay's `setup.bash` on the UAV. `stage` builds separately on both hosts. `activate` switches the release and checks that GNSS reaches the UAV. `rollback` restores the previous pair.

```bash
./scripts/deploy_docklink.sh --help
./scripts/deploy_docklink.sh stage "$DOCK_SSH" "$UAV_SSH" "$RELEASE" "$PX4_SETUP"
./scripts/deploy_docklink.sh activate "$DOCK_SSH" "$UAV_SSH" "$RELEASE"
# Restore the previous release when needed.
./scripts/deploy_docklink.sh rollback "$DOCK_SSH" "$UAV_SSH" "$RELEASE"
```

License Apache-2.0.
