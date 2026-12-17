# BUG REPORT — Multi-AMR Coverage System

Tất cả các lỗi dưới đây đều được tái hiện, chẩn đoán bằng bằng chứng thực nghiệm (GDB backtrace, ROS 2 CLI, SDF/URDF inspection) và kiểm chứng sau khi sửa.

---

## BUG-01 — Gazebo Server Segmentation Fault (`exit code -11`)
- **Severity:** CRITICAL (P0)
- **Trạng thái:** FIXED & VERIFIED
- **Triệu chứng:** `gzserver` chạy world `room.sdf` bình thường nhưng crash ngay (`exit code -11`, SIGSEGV) khi spawn robot bằng `spawn_one.launch.py` hoặc `two_robots.launch.py`.
- **Root Cause (đã xác minh bằng GDB):**
  - Stack trace tại Thread 48 (`gzserver`): `libgazebo_ode.so.11` (`dSpaceCollide2`) ← `ODEMultiRayShape::UpdateRays()` ← `MultiRayShape::Update()` ← `RaySensor::UpdateImpl()`.
  - Trong `mobile2_bot_macro.urdf.xacro`, link `lidar` khai báo `<collision>` dùng mesh `package://mobile2_bot_description/meshes/lidar.stl`. Gazebo chuyển đổi thành `model://mobile2_bot_description/meshes/lidar.stl`. Do `GAZEBO_MODEL_PATH` không chứa thư mục cha của package share (`BUG-02`), mesh `lidar.stl` không resolve được, tạo collision trimesh rỗng/NULL trong ODE; ngay bước quét ray đầu tiên của LiDAR, `dSpaceCollide2` truy cập con trỏ NULL gây SIGSEGV.
- **Khắc phục:** Tự động cấu hình `GAZEBO_MODEL_PATH` theo package share trong `gazebo.launch.py` (không hardcode user path).

## BUG-02 — Không resolve được mesh URI (`model://mobile2_bot_description/...`)
- **Severity:** CRITICAL (P0)
- **Trạng thái:** FIXED & VERIFIED
- **Root Cause:** Tất cả file `.stl` hợp lệ và có trong `src/` lẫn `install/.../share/mobile2_bot_description/meshes/`, nhưng `GAZEBO_MODEL_PATH` mặc định chỉ có `/usr/share/gazebo-11/models`, thiếu đường dẫn `.../install/mobile2_bot_description/share`.
- **Khắc phục:** Dùng `ament_index_python.packages.get_package_share_directory('mobile2_bot_description')` và `SetEnvironmentVariable` trong `gazebo.launch.py` để thêm `os.path.dirname(pkg_share_dir)` vào `GAZEBO_MODEL_PATH`.

## BUG-03 — Material chưa được định nghĩa đúng (`silver`, `Gazebo/Silver`)
- **Severity:** LOW (P2)
- **Trạng thái:** FIXED & VERIFIED
- **Root Cause:**
  1. `mobile2_bot_macro.urdf.xacro` dùng `<material name="silver"/>`, trong khi `materials.xacro` định nghĩa `mobile2_bot_silver`.
  2. `mobile2_bot.gazebo` đặt `body_color = "Gazebo/Silver"`, nhưng `gazebo.material` của Gazebo 11 không có `Gazebo/Silver` (chỉ có `Gazebo/Grey`).
- **Khắc phục:** Đổi `silver` → `mobile2_bot_silver` và `Gazebo/Silver` → `Gazebo/Grey`.

## BUG-04 — Thiếu launch argument `use_sim_time` trong `spawn_one.launch.py`
- **Severity:** MEDIUM (P1)
- **Trạng thái:** FIXED & VERIFIED
- **Root Cause:** `spawn_one.launch.py` dùng `LaunchConfiguration('use_sim_time')` cho `robot_state_publisher` nhưng không khai báo `DeclareLaunchArgument('use_sim_time', default_value='true')`.
- **Khắc phục:** Thêm `DeclareLaunchArgument('use_sim_time', default_value='true')` và ép kiểu `ParameterValue(..., value_type=bool)`.

## BUG-05 — Gazebo Master port conflict (cổng 11345)
- **Severity:** MEDIUM (P1)
- **Trạng thái:** MITIGATED
- **Root Cause:** Tiến trình `gzserver` cũ chưa thoát chiếm cổng `11345`. Ngoài ra `gzserver` có thể treo khi nhận `SIGTERM` trong lúc tắt.
- **Khắc phục:** Dùng `IncludeLaunchDescription` thay vì `ExecuteProcess` lồng launch trong `coverage_demo.launch.py` để Ctrl+C truyền `SIGINT` sạch tới tất cả node.

## BUG-06 — README chỉ dẫn sai tên package (`mobile_bot_bringup`)
- **Severity:** HIGH (P1)
- **Trạng thái:** FIXED & VERIFIED
- **Root Cause:** `README.md` ghi `ros2 launch mobile_bot_bringup main_simulation.launch.py` và đường dẫn RViz `~/mobile_bot_ws/...` không tồn tại.
- **Khắc phục:** Cập nhật `README.md` sử dụng `mobile2_bot_description`, `coverage_demo.launch.py`, `main_simulation.launch.py` và `ros2 pkg prefix --share`.

## BUG-07 — Thiếu bản đồ tĩnh cho Nav2 và hardcode `/home/anuragpa/maps/global_map.yaml`
- **Severity:** HIGH (P1)
- **Trạng thái:** FIXED & VERIFIED
- **Root Cause:** Repository thiếu `maps/global_map.yaml` và `global_map.pgm`; `multi_robot_navigation.launch.py`, `nav2_robot1.yaml`, `nav2_robot2.yaml` đều hardcode `/home/anuragpa/maps/global_map.yaml`. Ngoài ra, `room.sdf` có `<state world_name='default'>` ghi đè pose ban đầu của `Untitled_0` và `unit_cylinder`.
- **Khắc phục:** Viết `scripts/generate_map_from_sdf.py` đọc hình học + `<state>` từ `room.sdf`, flood-fill từ `(0.0, 0.0)` để tách chính xác free floor (`0`, `33319` ô = `83.30 m²`), occupied (`100`, `4312` ô) và unknown bên ngoài (`-1`, `35809` ô), xuất `maps/global_map.{pgm,yaml}`, cập nhật `setup.py` và bỏ toàn bộ đường dẫn `/home/anuragpa/`.

## BUG-08 — Rosdep không resolve `ament_python`
- **Severity:** LOW (P2)
- **Trạng thái:** FIXED & VERIFIED
- **Root Cause:** `mobile2_bot_description/package.xml` khai báo nhầm `<buildtool_depend>ament_python</buildtool_depend>` (đây là `build_type`, không phải rosdep key).
- **Khắc phục:** Bỏ `<buildtool_depend>ament_python</buildtool_depend>` và bổ sung đầy đủ các runtime dependencies (`gazebo_plugins`, `nav2_bringup`, `slam_toolbox`, `nav2_simple_commander`, `lifecycle_msgs`, `tf_transformations`, `python3-numpy`). `rosdep check --from-paths src --ignore-src -r` báo `All system dependencies have been satisfied`.

## BUG-09 — Gazebo simulation bị giới hạn RTF ở 0.2 (`real_time_update_rate = 200`)
- **Severity:** HIGH (P1)
- **Trạng thái:** FIXED & BENCHMARKED
- **Root Cause:** `room.sdf` đặt `max_step_size=0.001` và `real_time_update_rate=200` → RTF danh định `0.001 * 200 = 0.2` (chậm 5 lần so với thời gian thực).
- **Khắc phục:** Đã benchmark 200 Hz (`RTF=0.187`), 500 Hz (`RTF=0.487`), 1000 Hz (`RTF=0.987`, CPU `gzserver` 19.8%), cập nhật lên `1000 Hz`.

## BUG-10 — Cảnh báo Gazebo không nghiêm trọng
- **Severity:** LOW (P3)
- **Trạng thái:** TRIAGED (Không ảnh hưởng vận hành)
- **Chi tiết:**
  - `Gazebo Classic reaches end-of-life`: cảnh báo vòng đời phần mềm, không ảnh hưởng baseline Humble/Gazebo 11.
  - `Ignoring XDG_SESSION_TYPE=wayland`: thông báo Qt/XWayland, giữ nguyên theo môi trường.
  - `KDL does not support a root link with an inertia`: cảnh báo chuẩn KDL cho `robot*base_link`, không ảnh hưởng TF của `robot_state_publisher` hoặc Nav2.

## BUG-11 — Các lỗi trong Multi-Robot Navigation & Coverage Stack (phát hiện thêm trong debug)
- **Severity:** HIGH (P1/P2)
- **Trạng thái:** FIXED & VERIFIED
- **Chi tiết các lỗi thực tế đã phát hiện và khắc phục:**
  1. **Trùng `/map` publisher:** `nav2_bringup/bringup_launch.py` khởi chạy `map_server` riêng trong từng namespace `/robot1` và `/robot2` rồi cùng remap lên `/map`. Đã tách thành một `map_server` dùng chung + `amcl` + `navigation_launch.py` riêng cho từng robot, đồng thời stagger thời điểm khởi động `robot1` (+2s) và `robot2` (+8s) để tránh nghẽn service `change_state`.
  2. **Nhiễu LAN `ROS_DOMAIN_ID=94` (`ROS_LOCALHOST_ONLY=0`):** Có node ngoại lai (`anchor_1..4` / `/uwb_simulator_system`) trên mạng phát `/tf` thời gian cũ gây `Clearing TF buffer` và làm `controller_server` kẹt TF. Cần chạy với `ROS_LOCALHOST_ONLY=1` (hoặc domain cô lập).
  3. **Thiếu `use_sim_time=True` ở `coverage_grid_server` và `coverage_dispatcher`:** Node mặc định dùng wall clock khiến stamp `/coverage_grid` và goal lệch với Nav2. Đã ép `use_sim_time=True`.
  4. **QoS `amcl_pose`:** `amcl` phát `TRANSIENT_LOCAL`, trong khi node coverage cũ subscribe `VOLATILE` nên bỏ lỡ pose khởi tạo. Đã đồng bộ `TRANSIENT_LOCAL`.
  5. **Treo `waitUntilNav2Active()`:** `BasicNavigator.waitUntilNav2Active()` không có timeout nếu gói `get_state` đầu rớt. Đã thay bằng kiểm tra `GetState` có timeout + retry và kiểm tra action `navigate_to_pose`.
  6. **Grid sơn đè tường / không hủy goal khi kết thúc / dừng sớm ở 20,000 ô BFS:** Đã giới hạn chỉ sơn trên ô `static_map_data[i] == 0`, tăng giới hạn BFS lên `100000`, thêm fallback tìm ô gần nhất theo toàn bản đồ, thêm `cancelTask()` khi đạt >= 98% hoặc hết mục tiêu khả thi, và hiệu chỉnh `robot_radius` từ `0.22 m` về `0.14 m` khớp kích thước robot thực (`0.15x0.125 m`).
