# AgileX Ranger Mini V3 — Livox Mid-360 3D LiDAR SLAM & Nav2 自主导航系统

本项目面向 **AgileX Ranger Mini V3**（双阿克曼转向底盘）与 **Livox Mid-360** 3D 激光雷达，同时提供 **Gazebo Fortress 仿真** 与 **实车硬件部署** 两套独立解耦的运行链路，涵盖 3D 激光惯性里程计（**FAST-LIO2**）、地面滤波感知（**Patchwork++**）、在线建图探索（`slam_toolbox`）、3D 点云配准定位（`icp_registration`）与 **Nav2** 自主规划避障控制。

---

## 核心技术特性

- **定位与建图（FAST-LIO2 + slam_toolbox / 3D ICP）**：
  - 前端采用 `FAST-LIO2` 融合 3D 点云与内置 200Hz IMU 输出高频位姿（`lidar_odom -> base_link`），不受车轮打滑影响；
  - 在线建图模式通过 `slam_toolbox` 发布 `map -> odom`（已收紧角度搜索窗与回环阈值，抑制走廊误匹配跳变）；已知地图纯定位模式通过 3D 点云 ICP 匹配定位。
- **3D 感知滤波（Patchwork++ + STVL）**：
  - 实车通过 `mid360_patchwork_filter_node` 执行 `Patchwork++` 自适应地面分割，过滤离地 `<= 0.20m` 的地面与低矮杂物（有效障碍离地高度约 `0.20m ~ 0.73m`），结合自车 CropBox、Mid-360 硬件置信度 Tag 过滤与 ROR 飞点剔除；
  - 代价地图采用 `SpatioTemporalVoxelLayer (STVL)` 实现 3D 体素障碍避障，并由 `speed_governor.py` 依据前向与侧向净空动态调节限速。
- **双规划器分流与事件触发重规划**：
  - 行为树（`navigate_to_pose_real_replan.xml`）通过自定义 `IsGoalInKnownSpace`（优先读取 `/map`）自动分流：
    - 目标在**已知区**：使用 `GridBasedKnown`（`allow_unknown=false`），严格沿已知通路行驶；
    - 目标在**未知区**：使用 `GridBased`（`allow_unknown=true`），支持穿越未知区域探索。
  - 采用 `5Hz TruncatePathLocal (4.5m) + IsPathInscribedValid` 在前方被堵时即时触发重规划，无障碍时不打断行驶；控制器采用 `RotationShimController + Ackermann MPPIController`。

---

## 一、环境加载与源码编译（通用）

每次开启新终端后，先加载工作区环境：

```bash
source /home/haha_hua/small_car/setup_env.sh
```

如需重新编译 `ranger_nav`（本仓库支持同时同步根目录及 `ros2_ws` 两个安装前缀）：

```bash
source /home/haha_hua/small_car/setup_env.sh
cd /home/haha_hua/small_car
colcon build --base-paths ros2_ws/src --packages-select ranger_nav --symlink-install
cd /home/haha_hua/small_car/ros2_ws
colcon build --packages-select ranger_nav --symlink-install
```

*(注：若在新建克隆环境中尚未包含底盘 SDK，请先在 `ugv_sdk/` 准备并编译官方 `ugv_sdk` 后再编译 `ranger_ros2`。)*

---

## 二、仿真启动（Gazebo Fortress）

仿真链路使用 `use_sim_time:=true`，对应配置位于 `ros2_ws/src/ranger_nav/config/nav2_params_gazebo.yaml` 与 `gazebo_*.launch.py`。

### 1. 仿真模式 A：无图在线建图与探索
```bash
source /home/haha_hua/small_car/setup_env.sh
ros2 launch ranger_nav gazebo_mapping.launch.py gui:=false use_rviz:=true
```
- 需要显示 Gazebo 3D 物理窗口可设置 `gui:=true`。
- 在 RViz 中点击 **2D Goal Pose**（向已知或未知灰色区域打点）即可自主建图探索。
- 建图完成后，另开终端一键保存 3D + 2D 地图：
  ```bash
  source /home/haha_hua/small_car/setup_env.sh
  ros2 run ranger_nav save_map.py
  ```
  默认保存至 `ros2_ws/src/ranger_nav/maps/ranger_map.{pcd,yaml,pgm}`。

### 2. 仿真模式 B：3D 点云 ICP 已知地图定位导航
```bash
source /home/haha_hua/small_car/setup_env.sh
ros2 launch ranger_nav gazebo_icp_navigation.launch.py gui:=false use_rviz:=true
```
- 默认加载仿真世界配套地图 `gazebo_world_map.{pcd,yaml,pgm}`（可通过 `pcd_path:=... map:=...` 替换）。
- 在 RViz 中支持 **2D Pose Estimate** 重定位，点击 **2D Goal Pose** 打点导航。

### 3. 仿真底层入口与自动化测试
```bash
# 全参数底层入口（mode 可选 nav / mapping，localization 可选 icp / amcl）
ros2 launch ranger_nav gazebo_navigation.launch.py mode:=nav localization:=icp gui:=false use_rviz:=true

# 发送单点目标或自动化多点巡航验证（结果输出到 logs/，已被 git 忽略）
ros2 run ranger_nav send_goals.py --goal 4.5 2.0 0.0
ros2 run ranger_nav send_goals.py
```

---

## 三、实车真机启动（AgileX Ranger Mini V3 + Livox Mid-360）

真机链路使用 `use_sim_time:=false`，对应配置位于 `nav2_params_real.yaml`、`mapper_params_online_async_real.yaml`、`fastlio_mid360_real.yaml` 与 `patchworkpp_real.yaml`。

### 0. 上车前硬件检查与 CAN 初始化
1. 检查雷达有线网口（`192.168.1.50`）与底盘 `can0`：
   ```bash
   cd /home/haha_hua/small_car
   ./setup_hardware.sh          # 仅检查网口与 CAN 状态
   ./setup_hardware.sh --can    # 若 can0 未拉起，自动初始化 can0 (500kbps)
   ```
2. 遥控器拨至 **CAN 指令控制模式**（解除驻车），启动建图/定位前保持小车**静止 2~3 秒**以完成 Livox IMU 水平初始化。
3. 每次启动前或切换模式时，先清理可能残留的后台节点：
   ```bash
   /home/haha_hua/small_car/kill_all.sh
   ```

### 1. 真机模式 A：在线边建图边导航（无需先验地图）
```bash
/home/haha_hua/small_car/kill_all.sh
source /home/haha_hua/small_car/setup_env.sh
ros2 launch ranger_nav real_mapping.launch.py navigation:=true
```
- **常用可选参数**：
  - `navigation:=false`：仅遥控建图，不启动 Nav2 导航栈；
  - `use_rviz:=false`：关闭本地 RViz；
  - `record_bag:=false`：关闭自动录包（默认 `true`，录包保存至 `bags/real_mapping_<时间戳>` 并更新 `bags/latest` 软链接）；
  - `start_chassis:=false` / `start_lidar:=false`：离线调试时跳过硬件驱动启动。
- **保存实车地图**：保持建图终端运行，新开终端执行：
  ```bash
  source /home/haha_hua/small_car/setup_env.sh
  ros2 run ranger_nav save_map.py
  ```

### 2. 真机模式 B：已知地图 3D ICP 纯定位自主导航
保存好 `ranger_map.{pcd,yaml,pgm}` 后，下次直接加载已知地图导航：
```bash
/home/haha_hua/small_car/kill_all.sh
source /home/haha_hua/small_car/setup_env.sh
ros2 launch ranger_nav real_icp_navigation.launch.py
```
- 若小车初始停放位姿与建图原点不一致，可在 RViz 中使用 **2D Pose Estimate** 给定大致位置，3D ICP 会自动收敛对齐。
- 支持通过 `pcd_path:=<路径> map:=<路径> can_port:=can0` 指定自定义地图或 CAN 口。

### 3. 结束运行安全清理
测试完毕或需要退出时执行（会先发送 `SIGINT` 让 rosbag 安全落盘，再清理所有节点）：
```bash
/home/haha_hua/small_car/kill_all.sh
```

---

## 四、目录结构与更多文档

- `ros2_ws/src/ranger_nav/`：核心导航、3D 感知、BT/Costmap 插件、Launch、参数配置与单元测试（详见 [README_MID360_NAV.md](ros2_ws/src/ranger_nav/README_MID360_NAV.md)）
- `ros2_ws/src/ranger_ros2/`：Ranger 底盘驱动（`ranger_base`、`ranger_bringup`、`ranger_msgs`）
- `setup_env.sh` / `setup_hardware.sh` / `kill_all.sh`：环境加载、硬件自检与一键清理脚本
