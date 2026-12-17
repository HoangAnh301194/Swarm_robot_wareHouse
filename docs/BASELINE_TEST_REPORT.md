# BASELINE TEST REPORT — Multi-AMR Coverage System

## 1. Môi trường thử nghiệm

- **OS / ROS / Sim:** Ubuntu 22.04.5 LTS, ROS 2 Humble, Gazebo Classic 11.10.2
- **Phần cứng:** Intel Core i3-1115G4 (2 cores / 4 threads @ 3.0–4.1 GHz), RAM 11 GiB
- **Cô lập DDS:** `ROS_DOMAIN_ID=77`, `ROS_LOCALHOST_ONLY=1`

## 2. Kết quả Benchmark Vật lý & Hiệu năng (TASK 7 / BUG-09)

World: `room.sdf`, 2 robot (`robot1`, `robot2`), `max_step_size = 0.001 s`:

| Cấu hình | Actual RTF | Scan Rate (Wall) | Scan Rate (Sim) | `gzserver` CPU | `gzserver` RAM | Ghi chú |
|---|---|---|---|---|---|---|
| `200 Hz`, `gui:=false`, `viz:=true` | 0.187 | 1.00 Hz | 5.00 Hz | 12.2% | 366.7 MB | Quá chậm (5x chậm hơn thực tế) |
| `500 Hz`, `gui:=false`, `viz:=true` | 0.487 | 2.50 Hz | 5.00 Hz | 16.6% | 366.2 MB | Ổn định |
| `1000 Hz`, `gui:=false`, `viz:=true` | **0.987** | **5.00 Hz** | **5.00 Hz** | 19.8% | 372.1 MB | Đạt ~1.0x real-time (chọn làm baseline) |
| `1000 Hz`, `gui:=false`, `viz:=false` | **0.985** | 5.00 Hz | 5.00 Hz | 20.8% | 372.3 MB | Chế độ benchmark nhẹ |

## 3. Kết quả Nghiệm thu từng Tầng

- **TASK 1 (GDB Crash Diagnosis):** Xác nhận SIGSEGV tại `libgazebo_ode.so.11` (`dSpaceCollide2`) trong `ODEMultiRayShape::UpdateRays()` do `lidar.stl` không resolve được khi thiếu `GAZEBO_MODEL_PATH`. Sau khi sửa: 0 crash.
- **TASK 2 (Single Robot):** `gazebo.launch.py` + `spawn_one.launch.py` (default args) xuất bản `/robot1/scan`, `/robot1/odom`, `/tf`, robot phản hồi `/robot1/cmd_vel`.
- **TASK 3 (Two Robots):** `two_robots.launch.py` chạy ổn định >120s (`02:01`), điều khiển `robot1` không ảnh hưởng `robot2`.
- **TASK 4 (Static Map):** `global_map.yaml` (`240x306`, `0.05 m/px`): `33,319` ô sàn (`83.30 m²`), `4,312` ô tường/vật cản, `35,809` ô unknown bên ngoài. Khớp chính xác LiDAR (`2.303 m` đo thực vs `2.304 m` hình học).
- **TASK 5 (AMCL + Nav2):** `/map_server`, `/robot{1,2}/amcl`, `/robot{1,2}/bt_navigator` đều `active [3]`; gửi goal đồng thời cho 2 robot đạt `TaskResult.SUCCEEDED` trong `49.6s` (ở mức 200 Hz trước khi tối ưu) với 0 lỗi TF.

## 4. Kết quả Nghiệm thu Coverage Toàn phần (TASK 6 & TASK 8)

- **Lệnh chạy:** `ros2 launch mobile2_bot_description coverage_demo.launch.py gui:=false rviz:=false`
- **Trạng thái kết thúc:** `MISSION FINISHED (no further feasible coverage goals remain)`
- **Tỷ lệ phủ cuối cùng:** **`96.20%`** (**`32,053 / 33,319`** ô sàn = `80.13 m² / 83.30 m²`)
- **Thời gian hoàn thành (wall time):** `~1,085 giây` (~18 phút, mẫu cuối `coverage_final_timeseries.csv` tại `1079s` là `96.15%`)
- **Tài nguyên toàn hệ thống (Gazebo + 2x Nav2 + Coverage):**
  - CPU tổng: `~96% – 105%` (trên 400% của 4 threads)
  - RAM tổng: `911.4 – 934.7 MB`
  - RTF trong lúc chạy full Nav2 + 2 robot: dao động `0.49 – 0.94` (trung bình ~`0.69`, log đầy đủ tại `results/metrics/coverage_final_timeseries.csv`)
- **Phân tích 3.80% ô chưa phủ (`1,266` ô):**
  - `safe_buf4_blacklisted = 2` ô (chỉ còn 2 ô đạt chuẩn `buffer=4` bị blacklist do nằm ở góc hẹp không có đường dẫn khả thi).
  - `near_wall <= 4 cells = 1,264` ô (`3.79%`): các ô nằm trong dải `<= 0.20 m` sát mép tường và góc nhọn quanh `Wall_14`/`Wall_15` và mép ngoài phòng, nơi bán kính an toàn của mục tiêu (`buffer=4` = `0.20 m`) cộng `xy_goal_tolerance = 0.15 m` và `brush_radius = 5` (`0.25 m`) không chạm tới phần góc nhọn. Để đạt >= 98% ở cải tiến tiếp theo có thể thêm bước quét biên (wall-following) hoặc giảm `xy_goal_tolerance` riêng cho các ô sát tường kết hợp `brush_radius = 6`.
