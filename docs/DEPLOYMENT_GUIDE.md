# DEPLOYMENT GUIDE — Multi-AMR Coverage System

## 1. Yêu cầu môi trường

- Ubuntu 22.04 LTS + ROS 2 Humble + Gazebo Classic 11
- Workspace: `~/swarm_ws`

## 2. Build workspace

```bash
source /opt/ros/humble/setup.bash
cd ~/swarm_ws
rosdep check --from-paths src --ignore-src -r
colcon build --symlink-install
source install/setup.bash
```

## 3. Khởi chạy hệ thống bằng một lệnh (Khuyến nghị)

> **Lưu ý quan trọng:** Luôn đặt `ROS_LOCALHOST_ONLY=1` (hoặc `ROS_DOMAIN_ID` riêng) khi demo để tránh nhận nhầm gói `/tf` hoặc `/clock` từ hệ thống ROS 2 khác trên mạng LAN.

### Chế độ Demo 2 Robot Baseline (Gazebo GUI + RViz2 + LiDAR rays):
```bash
export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source ~/swarm_ws/install/setup.bash
ros2 launch mobile2_bot_description coverage_demo.launch.py
```

### Chế độ Demo 3-Robot Swarm (Khuyến nghị — kèm vẽ quỹ đạo trên RViz2):
```bash
export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source ~/swarm_ws/install/setup.bash
ros2 launch mobile2_bot_description swarm_3_demo.launch.py
```
*(RViz2 dùng `multi3_robot.rviz`, tự vẽ quỹ đạo thực tế `/{robot}/trajectory` với màu Đỏ / Xanh lá / Xanh dương cho `robot1` / `robot2` / `robot3`).*

### Chế độ 4-Robot Swarm (Mở rộng 4 AMR phối hợp trên bản đồ chung):
```bash
export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source ~/swarm_ws/install/setup.bash
ros2 launch mobile2_bot_description swarm_4_demo.launch.py
```
*(Hoặc truyền tham số `num_robots:=4` cho `coverage_demo.launch.py`, ví dụ thêm `gui:=false rviz:=false visualize_lidar:=false` để chạy headless nhẹ hơn).*

### Chế độ Headless / Benchmark nhẹ (không GUI, tắt hiển thị tia LiDAR):
```bash
export ROS_LOCALHOST_ONLY=1
source /opt/ros/humble/setup.bash
source ~/swarm_ws/install/setup.bash
ros2 launch mobile2_bot_description coverage_demo.launch.py gui:=false rviz:=false visualize_lidar:=false
```

Nhấn `Ctrl+C` để tắt toàn bộ các node và Gazebo. Nếu còn tiến trình cũ chiếm cổng 11345:
```bash
pkill -x gzserver gzclient
```

## 4. Khởi chạy từng tầng độc lập (phục vụ kiểm thử/debug)

1. **Gazebo World:** `ros2 launch mobile2_bot_description gazebo.launch.py`
2. **Spawn 1 robot:** `ros2 launch mobile2_bot_description spawn_one.launch.py`
3. **Spawn 2 robot:** `ros2 launch mobile2_bot_description two_robots.launch.py`
4. **Spawn N robot (ví dụ 4 robot):** `ros2 launch mobile2_bot_description swarm_robots.launch.py num_robots:=4`
5. **Map Server + AMCL + Nav2 (N robot):** `ros2 launch mobile2_bot_description multi_robot_navigation.launch.py num_robots:=4`
6. **Coverage Grid Server:** `ros2 run mobile2_bot_coverage coverage_grid_server --ros-args -p robots:="['robot1','robot2','robot3','robot4']"`
7. **Coverage Dispatcher:** `ros2 run mobile2_bot_coverage coverage_dispatcher --ros-args -p robots:="['robot1','robot2','robot3','robot4']"`
8. **RViz2 (2 hoặc 4 robot):** `rviz2 -d $(ros2 pkg prefix --share mobile2_bot_description)/config/multi4_robot.rviz` (hoặc `multi2_robot.rviz`)

## 5. Tái tạo bản đồ tĩnh từ `room.sdf`

```bash
python3 src/mobile2_bot_description/scripts/generate_map_from_sdf.py \
  --sdf src/mobile2_bot_description/worlds/room.sdf \
  --out-dir src/mobile2_bot_description/maps
```
