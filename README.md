# AgileX Ranger Mini V3 - MID-360 3D 激光雷达与高精度导航定位系统

本项目为 AgileX Ranger Mini V3 全向/差速移动机器人在 Gazebo Fortress 仿真环境中的全套感知、建图、3D 点云匹配定位与自主导航系统。
雷达配置为大疆 **Livox MID-360 3D 激光雷达**（提供 32 线密集 3D 点云与 100Hz 6 轴 IMU），集成了 **FAST-LIO 激光惯性里程计**、**点云地面分割感知**、**SLAM 在线建图与探索**、**3D 点云 ICP 配准定位** 与 **Navigation2 (Nav2)** 高精度打点导航系统。

---

## 模块架构与功能说明

1. **传感器仿真**：Gazebo 仿真中配置 MID-360 3D 点云（`/livox/lidar/pointcloud/points`）与 6 轴 IMU（`/livox/imu`）。
2. **感知与里程计链路**：
   - `imu_complementary_filter` 姿态滤波。
   - `fast_lio` 误差状态卡尔曼滤波（ESIKF）高频解算 6-DOF 位姿，发布 `lidar_odom -> base_link`。
   - `linefit_ground_segmentation` 实时 3D 点云地面滤除与立体障碍物提取。
   - `pointcloud_to_laserscan` 障碍物点云投影转 2D 平面激光扫描（`/scan`）。
3. **无图建图与未知环境打点探索**：
   - 基于 `slam_toolbox` 在线异步建图，实时更新与输出全局地图。
   - Nav2 全局规划器开启 `allow_unknown: true` 与 `track_unknown_space: true`，允许向未知迷雾区域打点探索开荒。
4. **一键双模保存地图**：
   - 触发 `/map_save` 服务导出 3D 稠密点云地图文件（`.pcd`）。
   - 触发 `nav2_map_server` 导出 2D 占用栅格地图文件（`.yaml` + `.pgm`）。
5. **3D 点云 ICP 匹配定位 (Pointcloud ICP Localization)**：
   - 基于 `icp_registration` 节点加载预存的 3D `.pcd` 点云地图。
   - 实时将当前 MID-360 点云与 3D 点云地图配准，发布 `map -> odom` TF，摆脱传统 AMCL 2D 激光定位局限。
   - 在 RViz 中支持 `2D Pose Estimate` 工具随时重定位。
6. **自主导航 (Nav2)**：
   - 全局路径规划：`nav2_navfn_planner` 快速生成无死锁平滑路径。
   - 局部运动控制：`nav2_mppi_controller` 前向轨迹优化输出 `/cmd_vel`。
   - 到达判定：`nav2_controller::StoppedGoalChecker`（容差 0.28m / 0.28rad，停稳判定，无多余绕圈）。

---

## 快速使用

### 1. 终端环境加载
在任何新终端中执行：
```bash
source /home/haha_hua/small_car/setup_env.sh
```

---

### 2. 模式 A：无图在线建图与打点探索 (Mapping & Exploration)
在没有预设地图的前提下启动，雷达实时建图，支持向未知未探索区域打点开荒：
```bash
# 启动无图建图与探索（默认开启 RViz，带 Gazebo GUI 可加 gui:=true）
ros2 launch ranger_nav gazebo_mapping.launch.py gui:=false use_rviz:=true
```
- **打点探索**：在 RViz 中点击顶部 **2D Goal Pose**，点击任意未知（灰色迷雾）区域，小车将自主规划前往开荒。
- **一键保存地图**：探索建图完成后，在另一个终端执行：
  ```bash
  ros2 run ranger_nav save_map.py
  ```
  该命令将自动同步保存：
  - 3D 点云地图：`ros2_ws/src/ranger_nav/maps/ranger_map.pcd`
  - 2D 栅格地图：`ros2_ws/src/ranger_nav/maps/ranger_map.yaml` 和 `.pgm`

---

### 3. 模式 B：3D 点云 ICP 匹配定位与打点导航 (Pointcloud Localization & Nav)
下次打开系统时，小车无需重新建图，根据预存的点云数据进行 3D 匹配定位并导航：
```bash
# 启动 3D 点云匹配定位与自主导航
ros2 launch ranger_nav gazebo_icp_navigation.launch.py gui:=false use_rviz:=true
```
- 系统将自动加载 `ranger_map.pcd` 广播至 `/cloud_pcd`（可在 RViz 中直观看到整张 3D 点云环境）。
- `icp_registration` 节点将当前实时 MID-360 雷达点云与点云地图匹配，毫米级精度解算全局位姿。
- 在 RViz 中点击 **2D Goal Pose** 设定目标，小车即可基于点云定位进行高精度打点导航。

---

### 4. 模式 C：全功能底层启动入口
```bash
ros2 launch ranger_nav gazebo_navigation.launch.py \
    mode:=nav \
    localization:=icp \
    gui:=false \
    use_rviz:=true
```
可配置参数：
- `mode`: `nav`（已知地图导航）或 `mapping`（在线无图建图与探索）
- `localization`: `icp`（3D 点云配准定位）或 `amcl`（传统 2D 激光定位）
- `pcd_path`: 自定义 3D PCD 点云地图路径
- `map`: 自定义 2D 栅格地图 yaml 路径
- `gui`: 是否开启 Gazebo 仿真窗口 (`true` / `false`)
- `use_rviz`: 是否开启 RViz 可视化界面 (`true` / `false`)
