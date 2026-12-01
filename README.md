# DockLink

DockLink exchanges GNSS measurements and status between a dock and a UAV using ROS 2 Jazzy and Zenoh over IP or NetBird. The UBX backend reads the GPSD raw stream and publishes one `LinkGps` v2 message per F9P measurement epoch. Each message carries position, NED velocity, the original timestamp, RTK status, and covariance when available.

## Build

Use Ubuntu 24.04, ROS 2 Jazzy, and colcon. The UAV build uses the `px4_msgs` submodule pinned to [v1.17.0](https://github.com/PX4/px4_msgs/tree/86d8239e962f6939e05c3737784f60c02fa884db). Use it with compatible PX4 1.17 firmware. The dock uses GPSD with the F9P. Both hosts need `zenoh-bridge-ros2dds` for network operation.

```bash
source /opt/ros/jazzy/setup.bash
git submodule update --init --recursive
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

For a UAV-only build, add `--packages-up-to docklink_uav_cpp` to the build command.

## Test

```bash
./scripts/test_single_machine_sitl.sh --dock-only
# Run after starting PX4 SITL and MicroXRCEAgent.
./scripts/test_single_machine_sitl.sh
# Test just the UAV against PX4 SITL.
./scripts/test_single_machine_sitl.sh --uav-only
```

## Run on the Dock and UAV

```bash
# On the dock
./scripts/run_dock_all.sh

# On the UAV, use the dock's actual IP address.
./scripts/run_uav_all.sh 100.x.y.z
```

The [shared launcher](scripts/run_docklink.sh) also supports running just one part. Use `./scripts/run_docklink.sh dock --local` or `./scripts/run_docklink.sh uav --local` for ROS 2 nodes only, and `./scripts/run_docklink.sh uav --bridge-only 100.x.y.z` for the UAV bridge alone. To run a fake Dock with Zenoh, use `./scripts/run_dock_all.sh gnss_backend:=fake`.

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

Use the [deployment tool](scripts/deploy_docklink.sh) with the [existing systemd services](autostart_systemd.md). Set the two SSH destinations and the release ID. The default build uses the initialized submodule on the UAV. To select an existing PX4 underlay, append the absolute path to its `setup.bash` on the UAV after the release ID. `activate` checks that GNSS reaches the UAV, and `rollback` restores the previous pair.

```bash
./scripts/deploy_docklink.sh --help
./scripts/deploy_docklink.sh stage "$DOCK_SSH" "$UAV_SSH" "$RELEASE"
./scripts/deploy_docklink.sh activate "$DOCK_SSH" "$UAV_SSH" "$RELEASE"
# Restore the previous release when needed.
./scripts/deploy_docklink.sh rollback "$DOCK_SSH" "$UAV_SSH" "$RELEASE"
```

License Apache-2.0.
