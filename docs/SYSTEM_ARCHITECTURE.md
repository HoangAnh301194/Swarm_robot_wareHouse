# SYSTEM ARCHITECTURE — Multi-AMR Coverage System

## 1. Tổng quan kiến trúc

Hệ thống điều phối hai robot tự hành differential-drive (`robot1`, `robot2`) phối hợp quét toàn bộ diện tích sàn khả thi trên cùng một bản đồ tĩnh `map`:

```text
+-------------------------------------------------------------------+
|                   Gazebo Classic 11 (1000 Hz)                     |
|  World: room.sdf  |  robot1 (0.0, 0.0)  |  robot2 (1.5, 1.0)      |
|  Plugins: libgazebo_ros_diff_drive.so, libgazebo_ros_ray_sensor.so|
+-----------------------+---------------------------+---------------+
                        | /robot1/{scan,odom}       | /robot2/{scan,odom}
                        | /tf (robot1odom->base)    | /tf (robot2odom->base)
                        v                           v
+----------------------------------+  +----------------------------------+
|   Namespace: /robot1             |  |   Namespace: /robot2             |
|   - amcl -> TF (map->robot1odom) |  |   - amcl -> TF (map->robot2odom) |
|   - planner_server (Navfn)       |  |   - planner_server (Navfn)       |
|   - controller_server (DWB)      |  |   - controller_server (DWB)      |
|   - bt_navigator                 |  |   - bt_navigator                 |
|   - local/global costmap         |  |   - local/global costmap         |
+----------------+-----------------+  +-----------------+----------------+
                 | /robot1/amcl_pose                    | /robot2/amcl_pose
                 | /robot1/navigate_to_pose             | /robot2/navigate_to_pose
                 +------------------+-------------------+
                                    |
        +---------------------------v---------------------------+
        |     Shared Map Server (/map, TRANSIENT_LOCAL)         |
        |     maps/global_map.yaml (240x306 @ 0.05m/px)         |
        +---------------------------+---------------------------+
                                    |
        +---------------------------v---------------------------+
        |     coverage_grid_server (/coverage_grid)             |
        |     - Chỉ đánh dấu vùng sàn static_map == 0           |
        |     - Nội suy đoạn di chuyển, brush_radius = 5 cells  |
        +---------------------------+---------------------------+
                                    |
        +---------------------------v---------------------------+
        |     coverage_dispatcher (MultiRobotDispatcher)        |
        |     - Readiness check: map, AMCL, lifecycle, actions  |
        |     - BFS tìm ô chưa quét gần nhất + reservation      |
        |     - Failure blacklist + >=98% / exhaustion handling |
        +-------------------------------------------------------+
```

## 2. Cấu trúc TF và Namespace

- **Global frame:** `map` (duy nhất từ `/map_server`).
- **Robot 1 TF:** `map -> robot1odom -> robot1base_link -> {robot1lidar, robot1left_wheel, robot1right_wheel}`.
- **Robot 2 TF:** `map -> robot2odom -> robot2base_link -> {robot2lidar, robot2left_wheel, robot2right_wheel}`.
- Toàn bộ node Nav2/AMCL của hai robot remap `tf` và `tf_static` về global `/tf` và `/tf_static`, nhưng giữ tách biệt hoàn toàn frame prefix (`robot1*` và `robot2*`) và topic namespace (`/robot1/*`, `/robot2/*`).

## 3. Thông số robot và Nav2 (đã xác minh từ source)

- **Robot geometry (`mobile2_bot_macro.urdf.xacro`):** thân `0.15 m × 0.10 m × 0.025 m`, đường kính bánh `0.05 m`, khoảng cách hai bánh `0.10 m`.
- **LiDAR (`mobile2_bot.gazebo`):** ray sensor, 360 tia, FOV 180° (`-1.5708` đến `+1.5708` rad), dải đo `0.12 – 12.0 m`, tần số `5.0 Hz`, nhiễu Gaussian `stddev = 0.01 m`.
- **Nav2 (`nav2_robot1.yaml`, `nav2_robot2.yaml`):** `robot_radius = 0.14 m`, `inflation_radius = 0.35 m`, `max_vel_x = 0.40 m/s`, `max_vel_theta = 1.5 rad/s`, `xy_goal_tolerance = 0.18 m`, `use_sim_time = True`.
