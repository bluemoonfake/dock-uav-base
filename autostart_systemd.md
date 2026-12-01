# Tự động khởi động DockLink bằng systemd

Tài liệu này hướng dẫn chạy DockLink tự động sau khi máy khởi động. Mỗi thiết bị dùng một service all-in-one; script chính quản lý Zenoh bridge và node ROS 2 tương ứng.

## 1. Mô hình service

```text
network-online.target
        │
        ├─ netbird.service       (nếu dùng VPN)
        ├─ gpsd.service          (Dock)
        └─ docklink-*.service
                ├─ Zenoh bridge
                └─ ROS 2 nodes
```

Dock chạy `scripts/run_dock_all.sh`. UAV chạy `scripts/run_uav_all.sh <DOCK_IP>`. Không tạo thêm service Zenoh riêng nếu bridge đã được khởi động bên trong hai script này.

## 2. Chuẩn bị

Thay các giá trị sau bằng thông tin trên máy của bạn:

```text
WORKSPACE_DIR=/home/your-user/docklink_cpp_ws
RUN_USER=your-user
DOCK_IP=100.x.y.z
ROS_DOMAIN_ID=42
```

Build và chạy tay trước khi bật autostart:

```bash
cd /home/your-user/docklink_cpp_ws
chmod +x scripts/*.sh
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
./scripts/run_dock_all.sh          # trên Dock
./scripts/run_uav_all.sh 100.x.y.z # trên UAV
```

Nếu chạy tay còn lỗi, hãy sửa môi trường hoặc script trước. Dock cần `gpsd`; UAV cần PX4/MicroXRCEAgent; cả hai cần `zenoh-bridge-ros2dds`.

## 3. Service Dock

Tạo file:

```bash
sudo nano /etc/systemd/system/docklink-dock-all.service
```

Nội dung:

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
ExecStartPre=/bin/sleep 5
ExecStart=/home/your-user/docklink_cpp_ws/scripts/run_dock_all.sh

Restart=always
RestartSec=5
TimeoutStartSec=60
KillSignal=SIGINT
KillMode=control-group

[Install]
WantedBy=multi-user.target
```

Nếu máy không dùng NetBird, xóa `netbird.service` khỏi `After` và `Wants`, đồng thời xóa dòng `Requires=netbird.service`. Cả backend GPSD và UBX đều dùng dịch vụ GPSD hiện tại. Để bật UBX, cài dependency bằng tài khoản dịch vụ, cấu hình `gnss_backend` trong Dock YAML và khởi động lại dịch vụ DockLink. Xem [cấu hình GNSS](docs/GNSS_CONFIGURATION.md) và [nâng cấp đồng bộ Dock–UAV](docs/GNSS_MIGRATION.md).

## 4. Service UAV

Tạo file:

```bash
sudo nano /etc/systemd/system/docklink-uav-all.service
```

Nội dung:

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
Environment=DOCK_NETBIRD_IP=100.x.y.z

ExecStartPre=/usr/bin/test -x /home/your-user/docklink_cpp_ws/scripts/run_uav_all.sh
ExecStartPre=/bin/sleep 5
ExecStart=/home/your-user/docklink_cpp_ws/scripts/run_uav_all.sh ${DOCK_NETBIRD_IP}

Restart=always
RestartSec=5
TimeoutStartSec=60
KillSignal=SIGINT
KillMode=control-group

[Install]
WantedBy=multi-user.target
```

`ExecStart` của systemd không thực hiện shell expansion giống terminal. Nếu muốn cố định IP, thay `${DOCK_NETBIRD_IP}` trực tiếp bằng IP thật, ví dụ `100.87.209.105`.

Nếu ứng dụng UAV cần một service khác như precision landing, thêm service đó vào `After`/`Wants` sau khi xác nhận tên unit thực tế. Chỉ dùng `Requires` nếu UAV phải dừng khi dependency thất bại.

## 5. Enable, start và kiểm tra

```bash
sudo systemctl daemon-reload

sudo systemctl enable docklink-dock-all.service
sudo systemctl restart docklink-dock-all.service
sudo systemctl status docklink-dock-all.service --no-pager -l
sudo journalctl -u docklink-dock-all.service -n 150 --no-pager -l
```

Trên UAV:

```bash
sudo systemctl daemon-reload
sudo systemctl enable docklink-uav-all.service
sudo systemctl restart docklink-uav-all.service
sudo systemctl status docklink-uav-all.service --no-pager -l
sudo journalctl -u docklink-uav-all.service -n 150 --no-pager -l
```

Theo dõi log trực tiếp:

```bash
sudo journalctl -u docklink-dock-all.service -f
sudo journalctl -u docklink-uav-all.service -f
```

## 6. Kiểm tra sau khi khởi động

```bash
ps -ef | grep -E "run_bridge|run_dock_all|run_uav_all|zenoh-bridge-ros2dds|dock_core|uav_core" | grep -v grep

source /opt/ros/jazzy/setup.bash
source /home/your-user/docklink_cpp_ws/install/setup.bash
ros2 topic list | grep -E "dock|uav"
ros2 topic echo /dock/dock_01/status --once
ros2 topic echo /uav/uav_01/status --once
```

Ở Dock cần thấy gpsd lắng nghe `2947`; ở UAV cần thấy các topic PX4 `/fmu/out/...`. Nếu không thấy topic peer, kiểm tra IP, firewall cổng `7447`, VPN và log của hai bridge.

## 7. Tắt hoặc gỡ autostart

```bash
sudo systemctl disable --now docklink-dock-all.service
sudo systemctl disable --now docklink-uav-all.service
```

Khi đổi từ các service cũ sang service mới, hãy dừng và disable service cũ để tránh chạy trùng node hoặc Zenoh bridge. Có thể liệt kê các unit liên quan bằng:

```bash
systemctl list-units --type=service --all | grep -E "docklink|zenoh|gpsd"
```

## 8. Chẩn đoán lỗi thường gặp

```bash
# Service and dependency errors
sudo systemctl status docklink-dock-all.service --no-pager -l
sudo journalctl -xeu docklink-dock-all.service --no-pager -l

# Bridge connection errors
sudo journalctl -u docklink-uav-all.service -n 300 --no-pager | grep -E "bridge|connect|7447|route"

# Service reaches the restart limit
sudo systemctl reset-failed docklink-dock-all.service
sudo systemctl reset-failed docklink-uav-all.service
```

Nguyên tắc kiểm tra là chạy từng lớp: chạy node ROS 2 local, kiểm tra topic, chạy bridge Dock, kiểm tra cổng `7447`, chạy bridge UAV, rồi mới bật service all-in-one.
