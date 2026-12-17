# DEBUG LOG — Multi-AMR Coverage System

Nhật ký các bước chẩn đoán và kiểm thử theo từng tầng từ TASK 0 đến TASK 8.

1. **TASK 0 — Environment Audit:**
   - Ubuntu 22.04.5 LTS, ROS 2 Humble, Gazebo Classic 11.10.2, CPU 4 threads (2 cores Intel i3-1115G4), RAM 11 GiB.
   - Tạo branch `fix/baseline-bringup`. Kiểm tra toàn bộ 4 file STL trong `src/` và `install/` đều hợp lệ (binary STL khớp kích thước).
   - Phát hiện `GAZEBO_MODEL_PATH` không chứa thư mục cha của `mobile2_bot_description/share`.

2. **TASK 1 — Diagnose Gazebo Crash (BUG-01 & BUG-02):**
   - Tái hiện crash khi chạy `gzserver` + `spawn_entity.py` dưới GDB: xác nhận Thread 48 (`gzserver`) nhận `SIGSEGV` tại `libgazebo_ode.so.11` (`dSpaceCollide2`) trong `ODEMultiRayShape::UpdateRays()`.
   - Kiểm chứng nguyên nhân: khi không có `GAZEBO_MODEL_PATH`, mesh `<collision>` `model://mobile2_bot_description/meshes/lidar.stl` không resolve được, dẫn tới trimesh NULL và crash ngay khi ray sensor cập nhật.
   - Thử nghiệm đặt `GAZEBO_MODEL_PATH=$(dirname "$PKG_SHARE"):$GAZEBO_MODEL_PATH`: spawn cả `robot1` và `robot2` thành công, không crash.

3. **TASK 2 & TASK 3 — Single & Multi-Robot Gazebo Simulation:**
   - Sửa `gazebo.launch.py` tự động thiết lập `GAZEBO_MODEL_PATH` theo `get_package_share_directory`, sửa `spawn_one.launch.py` thêm `use_sim_time` (`BUG-04`), sửa material `mobile2_bot_silver` / `Gazebo/Grey` (`BUG-03`), thêm `gui` và `visualize_lidar` arguments.
   - Kiểm chứng `spawn_one.launch.py`: `/robot1/scan`, `/robot1/odom`, `/robot1/cmd_vel`, TF `robot1odom -> robot1lidar` hoạt động.
   - Kiểm chứng `two_robots.launch.py`: `gzserver` chạy liên tục > 120 giây (đo `02:01`, CPU 7.9%, RAM 3.2%), hai robot di chuyển và TF độc lập.

4. **TASK 4 — Static Global Map Generation (BUG-07):**
   - Truy vấn `gz model` thực tế và parse `<state world_name='default'>` trong `room.sdf` để lấy pose chính xác của `Untitled_0`, `unit_box`, `unit_box_0`, `unit_cylinder`.
   - Sinh `maps/global_map.pgm` & `global_map.yaml` (240x306 @ 0.05 m/px, flood-fill không rò rỉ: 33,319 free cells = 83.30 m², 4,312 occupied, 35,809 unknown). Đối chiếu khoảng cách LiDAR thực tế `2.303 m` khớp hình học `2.304 m`.

5. **TASK 5 — Multi-Robot AMCL & Nav2:**
   - Phát hiện hai lỗi mới: (a) `bringup_launch.py` tạo 2 `map_server` cùng phát lên `/map` và gây nghẽn `change_state` khi bật 16 node cùng lúc; (b) máy đang ở `ROS_DOMAIN_ID=94`, `ROS_LOCALHOST_ONLY=0` nên bị nhiễu `/tf` (`anchor_1..4`, `/uwb_simulator_system`) từ mạng LAN gây `Clearing TF buffer`.
   - Tách thành 1 `map_server` chung + `amcl` + `navigation_launch.py` staggered (+2s, +8s) và cô lập `ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1`. Kết quả: cả hai robot hoàn thành goal `TaskResult.SUCCEEDED` trong 49.6s với 0 lỗi TF.

6. **TASK 7 (Physics Benchmark — BUG-09) & TASK 6/8 (Autonomous Coverage + One-Command Launch):**
   - Benchmark 3 mức physics update rate:
     - `200 Hz`: RTF = `0.187`, scan_wall = `1.00 Hz`, CPU = `12.2%`, RAM = `366.7 MB`
     - `500 Hz`: RTF = `0.487`, scan_wall = `2.50 Hz`, CPU = `16.6%`, RAM = `366.2 MB`
     - `1000 Hz`: RTF = `0.987`, scan_wall = `5.00 Hz`, CPU = `19.8%`, RAM = `372.1 MB`
   - Cập nhật `room.sdf` lên `1000 Hz`.
   - Sửa `coverage_grid_server.py` (chỉ sơn sàn `static_map == 0`, `use_sim_time=True`, QoS `TRANSIENT_LOCAL`) và `coverage_dispatcher.py` (thay `waitUntilNav2Active()` bằng kiểm tra `GetState` có timeout + action server ready, BFS `max_iterations=100000`, `cancelTask()` khi hoàn tất/hết mục tiêu).
   - Hiệu chỉnh `nav2_robot1.yaml` & `nav2_robot2.yaml` khớp kích thước robot (`robot_radius: 0.14`, `inflation_radius: 0.35`, `max_vel_x: 0.40`, `max_vel_theta: 1.5`, `xy_goal_tolerance: 0.18`).
   - Tạo `coverage_demo.launch.py` và chạy nghiệm thu toàn phần.
