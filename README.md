# AgileX Ranger Mini V3 - MID-360 3D 激光雷达与高精度打点导航

本项目为 AgileX Ranger Mini V3 全向/差速移动机器人在 Gazebo Fortress 仿真环境中的全套感知与自主导航系统。
雷达配置升级为大疆 **Livox MID-360 3D 激光雷达**（提供 32 线密集 3D 点云与 100Hz 6 轴 IMU），基于参考工程进行二次开发，集成了 **FAST-LIO 激光惯性里程计**、**点云地面分割感知** 与 **Navigation2 (Nav2)** 高精度打点导航系统。

---

## 模块架构与功能说明

1. **传感器仿真**：Gazebo 仿真中配置 MID-360 3D 点云（`/livox/lidar/pointcloud/points`）与 6 轴 IMU（`/livox/imu`）。
2. **感知链路**：
   - `imu_complementary_filter` 姿态滤波。
   - `linefit_ground_segmentation` 实时 3D 点云地面滤除与立体障碍物提取。
   - `pointcloud_to_laserscan` 障碍物点云投影转 2D 平面激光扫描（`/scan`）。
3. **高精度里程计**：
   - `fast_lio` 误差状态卡尔曼滤波（ESIKF）高频解算 6-DOF 位姿，发布 `lidar_odom -> base_link`。
4. **自主导航 (Nav2)**：
   - 全局路径规划：`nav2_navfn_planner` 快速生成无死锁平滑路径。
   - 局部运动控制：`nav2_mppi_controller` 前向轨迹优化输出 `/cmd_vel`。
   - 到达判定：`nav2_controller::StoppedGoalChecker`（容差 0.28m / 0.28rad，停稳判定，无多余绕圈）。

---

## 快速使用

### 1. 终端环境加载
```bash
source /home/haha_hua/small_car/setup_env.sh
```

### 2. 启动仿真与导航
- **图形化界面（推荐桌面调试）**：
  ```bash
  ros2 launch ranger_nav gazebo_navigation.launch.py gui:=true use_rviz:=true
  ```
- **无头模式（适用于服务器或终端测试）**：
  ```bash
  ros2 launch ranger_nav gazebo_navigation.launch.py gui:=false use_rviz:=false
  ```

### 3. 打点导航交互与测试
- **在 RViz 中打点**：使用顶部 **2D Goal Pose** 工具，在地图上任意位置点击设定目标。
- **命令行发送单点目标**：
  ```bash
  ros2 run ranger_nav send_goals.py --goal 4.5 2.0 0.0
  ```
- **自动化执行预设多航点**：
  ```bash
  ros2 run ranger_nav send_goals.py
  ```

验证结果输出至：`logs/verification.json` 与 `logs/odom_trace.csv`。
