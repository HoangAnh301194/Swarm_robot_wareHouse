# CURRENT STATUS — Multi-AMR Coverage System

**Cập nhật lần cuối:** 2026-12-18  
**Branch:** `fix/baseline-bringup`

| ID | Hạng mục | Trạng thái | Ghi chú thực tế |
|---|---|---|---|
| P01 | Kiểm tra môi trường Ubuntu | PASS | Ubuntu 22.04.5 LTS (`jammy`), amd64 |
| P02 | Kiểm tra ROS 2 Humble | PASS | `ros-humble-*` đầy đủ |
| P03 | Kiểm tra Gazebo Classic | PASS | Gazebo 11.10.2 |
| P04 | Clone repository | PASS | `/home/hoang_anh/swarm_ws` |
| P05 | Cài dependencies | PASS | Đầy đủ runtime dependencies |
| P06 | Rosdep | PASS | Sửa `package.xml` (`BUG-08`), `rosdep check` đạt `All system dependencies have been satisfied` |
| P07 | Build workspace | PASS | `colcon build --symlink-install` sạch |
| P08 | Khởi động Gazebo World độc lập | PASS | `gazebo.launch.py` |
| P09 | Spawn robot 1 | PASS | Sửa `GAZEBO_MODEL_PATH` (`BUG-01`, `BUG-02`), material (`BUG-03`), `use_sim_time` (`BUG-04`), không crash |
| P10 | Spawn đồng thời hai robot | PASS | `two_robots.launch.py` ổn định >120s (`02:01`), TF & điều khiển độc lập |
| P11 | Kiểm tra LiDAR và odometry | PASS | `/robot{1,2}/scan` (5 Hz), `/robot{1,2}/odom`, `/tf` hợp lệ |
| P12 | Tạo static map | PASS | `maps/global_map.{pgm,yaml}` sinh từ `room.sdf` (`240x306 @ 0.05m`) |
| P13 | AMCL và Nav2 | PASS | 1 `/map_server` chung + 2 stack AMCL/Nav2 active, đạt goal `SUCCEEDED` |
| P14 | Coverage Grid Server | PASS | Chỉ sơn sàn (`static_map == 0`), `use_sim_time=True`, QoS `TRANSIENT_LOCAL` |
| P15 | Coverage Dispatcher | PASS | Pure async `ActionClient`, readiness checks, patch blacklisting, tự kết thúc |
| P16 | Autonomous Multi-AMR Coverage (2 robot) | PASS (96.20%) | `coverage_demo.launch.py` chạy tự động từ 0% tới `MISSION FINISHED` ở **96.20%** (`32,053 / 33,319` ô) |
| P17 | Mở rộng 4-Robot Swarm (`swarm_4_demo.launch.py`) | SMOKE PASS | Đã kiểm chứng spawn 4 robot, `/robot1..4` AMCL + Nav2 active, điều phối goal và cả 4 robot di chuyển (`1.45% -> 8.69%` trong 65s); nghiệm thu full coverage để người dùng tự chạy |
| P18 | Cấu hình Demo 3-Robot & Vẽ Quỹ Đạo (`swarm_3_demo.launch.py`) | SMOKE PASS | Spawn 3 robot (`robot1..3`), AMCL + Nav2 active, phát `/robot{1,2,3}/trajectory` (`nav_msgs/Path`) hiển thị trên `multi3_robot.rviz` (Đỏ/Xanh lá/Xanh dương), kiểm chứng 65s (`1.09% -> 4.88%`, 28/13/25 điểm quỹ đạo) |
