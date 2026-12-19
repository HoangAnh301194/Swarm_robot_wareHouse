# Swarm Robot Warehouse — Hệ thống Robot Quét Dọn Kho Hàng

Dự án mô phỏng điều phối đội robot AMR quét dọn nhà xưởng trên **ROS 2 Humble + Gazebo Classic 11 + Nav2 + CycloneDDS**, hỗ trợ cả 2 kiến trúc:
- **Phân tán bất đồng bộ (`distributed` + `asynchronous`)** trên nhánh `swarm-decentralized`: mỗi robot chạy một `swarm_agent` độc lập, tự đấu giá làn quét theo quorum (`len(roster)//2 + 1`) và chia sẻ bản đồ coverage ngang hàng qua DDS.
- **Tập trung (`centralized`)**: dùng `coverage_dispatcher` chia vùng 2D (X + Y) tự động, hỗ trợ thêm robot động bằng **Publish Point** trên RViz2 và tự quay về dock sạc.

---

## 1. Chuẩn bị môi trường (Terminal mới)

```bash
export ROS_LOCALHOST_ONLY=1
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI="file:///home/hoang_anh/swarm_ws/install/mobile2_bot_description/share/mobile2_bot_description/config/cyclonedds_local.xml"
source /opt/ros/humble/setup.bash
source ~/swarm_ws/install/setup.bash
```

*(Có thể thêm 3 dòng `ROS_LOCALHOST_ONLY` và `source` vào `~/.bashrc` để không phải gõ lại mỗi lần mở terminal.)*

---

## 2. Build Workspace

```bash
cd ~/swarm_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mobile2_bot_description mobile2_bot_coverage --parallel-workers 2
source install/setup.bash
```

---

## 3. Các lệnh chạy mô phỏng (chỉ cần 1 terminal)

### A. Chế độ Phân tán Bất đồng bộ (`distributed` + `asynchronous`)
Chạy mặc định **2 robot** trên bản đồ nhỏ (`6×6 m`):
```bash
ros2 launch mobile2_bot_description coverage_demo.launch.py \
  coordination_mode:=distributed \
  auction_mode:=asynchronous \
  map_profile:=small
```
- Đổi số robot (`1`–`4`): thêm `num_robots:=3` hoặc `num_robots:=4`.
- Chạy bản đồ kho lớn (`global_map`): đổi `map_profile:=room`.
- Chạy nhẹ (tắt Gazebo GUI, chỉ mở RViz2): thêm `gui:=false`.

### B. Chế độ Tập trung (`centralized` — có Publish Point thêm robot)
```bash
ros2 launch mobile2_bot_description coverage_demo.launch.py \
  coordination_mode:=centralized \
  map_profile:=small
```
- Khi Gazebo và RViz2 đã mở, chọn **Publish Point** trên thanh công cụ RViz2 và click lên sàn trống để spawn thêm robot mới giữa chừng (tối đa 6 robot hiển thị sẵn trên RViz2).

### C. Quét bản đồ mới bằng SLAM thủ công (`small_map`)
```bash
ros2 launch mobile2_bot_description manual_slam.launch.py
```
Mở thêm terminal điều khiển robot bằng bàn phím:
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/robot1/cmd_vel
```
Lưu bản đồ sau khi quét xong:
```bash
ros2 run nav2_map_server map_saver_cli -f ~/swarm_ws/src/mobile2_bot_description/maps/small_map
```

---

## 4. Kiểm tra Unit Test (48 tests)

```bash
cd ~/swarm_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 -m pytest src/mobile2_bot_coverage/test/test_swarm*.py -v
```

---

## 5. Cấu trúc chính

```text
src/
├── mobile2_bot_coverage/        # Điều phối & thuật toán quét phủ
│   ├── mobile2_bot_coverage/
│   │   ├── swarm_agent.py       # Agent độc lập trên từng robot (sync + async)
│   │   ├── swarm_protocol.py    # Giao thức bản tin v2, ClaimKey, PeerTracker
│   │   ├── swarm_auction.py     # Tính cost & chọn bid xác định
│   │   ├── swarm_reservation.py # Bảng reservation theo quorum, lease, quarantine
│   │   ├── swarm_core.py        # Chia làn quét, bitmap coverage, Rounds baseline
│   │   ├── coverage_dispatcher.py   # Bộ điều phối tập trung (2D BFS + dock)
│   │   ├── coverage_grid_server.py  # Hiển thị lưới đã quét & trajectory lên RViz2
│   │   └── dynamic_robot_spawner.py # Spawn robot động từ /clicked_point
│   └── test/                    # Bộ test unit & fault-injection (48 tests)
└── mobile2_bot_description/     # Mô hình robot, Gazebo worlds, maps, Nav2, RViz2
    ├── config/                  # nav2_robot1.yaml, cyclonedds_local.xml, multi*.rviz
    ├── launch/                  # coverage_demo.launch.py, manual_slam.launch.py, ...
    ├── maps/                    # small_map.*, global_map.*
    ├── worlds/                  # small_room.sdf, room.sdf
    └── urdf/                    # Mô tả động học/động lực học robot
```
