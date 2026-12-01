# Start DockLink with systemd

Use one systemd service on each host. The [Dock launcher](scripts/run_dock_all.sh) starts the Dock ROS 2 nodes and Zenoh bridge. The [UAV launcher](scripts/run_uav_all.sh) starts the UAV ROS 2 node and its Zenoh bridge. Each launcher manages its own bridge.
Both service entry points use the [shared launcher](scripts/run_docklink.sh). For standalone diagnostics, use its `--local` or `--bridge-only` mode.

## Prepare both hosts

- Follow the [README build instructions](README.md#build). Both hosts must have the same `LinkGps` v2 interface and a readable `install/setup.bash` in their DockLink workspace.
- Install `zenoh-bridge-ros2dds` on both hosts and make it available on the service's `PATH`.
- On the Dock, GPSD serves the F9P on TCP port 2947 by default. Both the default `gpsd` backend and the optional `ubx` backend use the existing GPSD service.
- On the UAV, start PX4 and MicroXRCEAgent through the existing workflow. DockLink subscribes to the PX4 topics under `/fmu/out/`.

Replace `your-user`, the workspace path, and the example Dock IP address in the commands and units below. Set `Group=` to the service user's actual group. Run each launcher by hand as that host's service user before enabling autostart.

```bash
# On the Dock
./scripts/run_dock_all.sh

# On the UAV, replace the example with the Dock's reachable IP.
./scripts/run_uav_all.sh 192.0.2.10
```

These units assume NetBird is already set up. For direct IP without NetBird, remove `netbird.service` from `After=` and `Wants=` and remove `Requires=netbird.service`. The shipped Zenoh configuration uses ROS domain `42`, local DDS discovery, and TCP port `7447` on the Dock.

## Dock service

Save this on the Dock as `/etc/systemd/system/docklink-dock-all.service`.

```ini
[Unit]
Description=DockLink Dock application
After=network-online.target netbird.service gpsd.socket gpsd.service
Wants=network-online.target netbird.service gpsd.socket gpsd.service
Requires=netbird.service
StartLimitIntervalSec=300
StartLimitBurst=30

[Service]
Type=simple
User=your-user
Group=your-user
WorkingDirectory=/home/your-user/docklink_cpp_ws
Environment=ROS_DOMAIN_ID=42
Environment=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
Environment=RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ExecStartPre=/usr/bin/test -x /home/your-user/docklink_cpp_ws/scripts/run_dock_all.sh
ExecStartPre=/usr/bin/test -r /home/your-user/docklink_cpp_ws/install/setup.bash
ExecStart=/home/your-user/docklink_cpp_ws/scripts/run_dock_all.sh
Restart=always
RestartSec=5
TimeoutStartSec=60
KillSignal=SIGINT
KillMode=control-group

[Install]
WantedBy=multi-user.target
```

## UAV service

Save this on the UAV as `/etc/systemd/system/docklink-uav-all.service`. Set `DOCK_NETBIRD_IP` to the Dock's reachable address. The launcher reads this variable when started without a positional IP argument.

```ini
[Unit]
Description=DockLink UAV application
After=network-online.target netbird.service
Wants=network-online.target netbird.service
Requires=netbird.service
StartLimitIntervalSec=300
StartLimitBurst=30

[Service]
Type=simple
User=your-user
Group=your-user
WorkingDirectory=/home/your-user/docklink_cpp_ws
Environment=ROS_DOMAIN_ID=42
Environment=ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
Environment=RMW_IMPLEMENTATION=rmw_fastrtps_cpp
Environment=DOCK_NETBIRD_IP=192.0.2.10
ExecStartPre=/usr/bin/test -x /home/your-user/docklink_cpp_ws/scripts/run_uav_all.sh
ExecStartPre=/usr/bin/test -r /home/your-user/docklink_cpp_ws/install/setup.bash
ExecStart=/home/your-user/docklink_cpp_ws/scripts/run_uav_all.sh
Restart=always
RestartSec=5
TimeoutStartSec=60
KillSignal=SIGINT
KillMode=control-group

[Install]
WantedBy=multi-user.target
```

## Enable and verify

Stop any manually started DockLink launchers before enabling the services. Run the block for the local host.

```bash
# On the Dock
sudo systemctl daemon-reload
sudo systemctl enable --now docklink-dock-all.service
systemctl status docklink-dock-all.service --no-pager
```

```bash
# On the UAV
sudo systemctl daemon-reload
sudo systemctl enable --now docklink-uav-all.service
systemctl status docklink-uav-all.service --no-pager
```

On the UAV, check that Dock GNSS reaches the local ROS graph.

```bash
cd /home/your-user/docklink_cpp_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset ROS_LOCALHOST_ONLY
ros2 topic echo /target/gnss --once --qos-reliability best_effort
```

Confirm `interface_version: 2`. With UBX enabled, check `timestamp_valid`, `measurement_fresh`, `position_valid`, and both velocity validity flags before using the sample in the EKF. The UAV defaults to `gnss_clocks_synchronized: false` in [uav.yaml](src/docklink_uav_cpp/config/uav.yaml). Verify UTC clock synchronization on both hosts before enabling it.

## Upgrade or roll back

Use the [SSH deployment tool](scripts/deploy_docklink.sh) from the checkout you want to deploy. It uses the units above and reads `WorkingDirectory` from each service. Use the service account for SSH and ensure it can run `sudo -n systemctl stop` and `sudo -n systemctl start` for its DockLink unit.

Set `DOCK_SSH` and `UAV_SSH` to the two SSH destinations and `RELEASE` to a new release ID. Initialize the `px4_msgs` submodule in the checkout before staging. To use an existing PX4 underlay, append the absolute path to its `setup.bash` on the UAV after the release ID.

```bash
./scripts/deploy_docklink.sh stage "$DOCK_SSH" "$UAV_SSH" "$RELEASE"
./scripts/deploy_docklink.sh activate "$DOCK_SSH" "$UAV_SSH" "$RELEASE"
# Restore the previous pair when needed.
./scripts/deploy_docklink.sh rollback "$DOCK_SSH" "$UAV_SSH" "$RELEASE"
```

`stage` builds both releases while services continue running. `activate` switches both services to the same release and checks for a v2 sample on the UAV. It attempts to restore the previous pair if verification fails. Use a maintenance window for activation and rollback.

To stage UBX, first verify that GPSD forwards F9P `NAV-PVT` data and that the two clocks are synchronized. Append `- ubx true` after the release ID to build with the submodule. To select an existing PX4 underlay, replace `-` with its setup path. The tool installs the pinned UBX dependency in that release's Python environment on the Dock. For a manual install, follow the [README UBX setup](README.md#run-on-the-dock-and-uav) and apply the settings from [dock.yaml](src/docklink_dock_cpp/config/dock.yaml) and [uav.yaml](src/docklink_uav_cpp/config/uav.yaml) to the running installation before restarting the units.

## Troubleshoot or stop

```bash
# On the Dock
sudo journalctl -u docklink-dock-all.service -n 100 --no-pager
systemctl status gpsd.service gpsd.socket
ss -ltn 'sport = :7447'
```

```bash
# On the UAV
sudo journalctl -u docklink-uav-all.service -n 100 --no-pager
ros2 topic list
```

If the service starts but no GNSS arrives, check the Dock endpoint and the path to TCP `7447`, the two Zenoh bridge logs, and the interface version on both hosts. For UBX, also check the GPSD raw stream and the UAV clock setting. After changing a unit file, run `sudo systemctl daemon-reload` and restart the affected unit. If it has reached the restart limit, run `sudo systemctl reset-failed <unit>` before restarting it.

To stop DockLink and disable autostart, run `sudo systemctl disable --now docklink-dock-all.service` on the Dock or `sudo systemctl disable --now docklink-uav-all.service` on the UAV.
