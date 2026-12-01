# DockLink SITL

Run DockLink on one machine with a simulated Dock and a PX4 x500 in Gazebo. The Dock publishes synthetic GNSS, and the UAV reads its own position from PX4 through MicroXRCEAgent. The test uses local ROS 2 discovery.

## Build

Use Ubuntu 24.04, ROS 2 Jazzy, rosdep, and colcon. The `px4_msgs` submodule is pinned to v1.17.0 to match PX4 1.17.

```bash
git clone --branch sitl --recurse-submodules https://github.com/bluemoonfake/dock-uav-base.git
cd dock-uav-base
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
```

For an existing checkout, use `git switch sitl` and `git submodule update --init --recursive` before building.

## Run the full simulation

Install Gazebo and `MicroXRCEAgent`, and prepare a separate PX4-Autopilot 1.17 checkout with the Gazebo SITL target. Use the same ROS domain in all terminals and the same UDP port for PX4 and the agent. The commands below use domain `78` and port `18894`.

**Terminal 1 · Start the agent**

```bash
MicroXRCEAgent udp4 -p 18894
```

**Terminal 2 · Start PX4 and Gazebo from the PX4-Autopilot checkout**

```bash
ROS_DOMAIN_ID=78 PX4_UXRCE_DDS_PORT=18894 HEADLESS=1 make px4_sitl gz_x500
```

Omit `HEADLESS=1` to open the Gazebo window.

**Terminal 3 · Run DockLink from its checkout**

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=78 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_LOCALHOST_ONLY
ros2 topic echo /fmu/out/vehicle_global_position --once --qos-reliability best_effort
./scripts/test_single_machine_sitl.sh
```

Look for a `/target/gnss` sample with `interface_version: 2`, `source: fake`, `position_valid: true`, and `velocity_valid: true`. `/uav/uav_01/gps` should report `source: px4_vehicle_global_position`. The script prints `[test] Done.` after the checks and keeps the nodes running. Review any `[FAIL]` lines before treating the test as passed. Press Ctrl+C in each terminal to stop the test, PX4, and the agent.

## Run one side

Run these from the DockLink checkout. Dock-only can run by itself. UAV-only needs PX4 and the agent running.

```bash
./scripts/test_single_machine_sitl.sh --dock-only
ROS_DOMAIN_ID=78 ./scripts/test_single_machine_sitl.sh --uav-only
```

For physical Dock and UAV setup, see the [experiment branch](https://github.com/bluemoonfake/dock-uav-base/tree/experiment).

License Apache-2.0.
