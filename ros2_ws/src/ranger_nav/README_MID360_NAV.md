# AgileX Ranger Mini V3 - MID-360 3D 点云与高精度打点导航指南

本项目将 AgileX Ranger Mini V3 小车在 Gazebo Fortress 仿真环境中的激光雷达升级为大疆 **Livox MID-360 3D 激光雷达**，支持稠密 3D 点云与内置 6 轴 IMU，并参考开源工程（`ref/pb_rm_simulation`）集成高精度激光惯性里程计（**FAST-LIO**）与 3D 点云地面分割感知链路，实现了基于 Navigation2（Nav2）的高精度多目标打点导航（Waypoint Navigation）。

---

## 1. 系统架构与数据流

```
                                      [Gazebo Fortress 仿真]
                                      /                   \
        /livox/lidar/pointcloud/points (3D点云 10Hz)    /livox/imu (IMU 100Hz)
                              \                         /
                       [ros_gz_bridge & odom_relay]
                              /                         \
            /livox/lidar/pointcloud                   /livox/imu
                  /                    \                    \
 [linefit_ground_segmentation]          \          [imu_complementary_filter]
           |                             \                  |
 /segmentation/obstacle                   \            /imu/data
           |                               \                /
 [pointcloud_to_laserscan]                  \              /
           |                                  [FAST-LIO]
         /scan                                    |
           |                               /Odometry 话题
           |                              (TF: lidar_odom -> base_link)
           \_________________  ___________________/
                             \/
               [Navigation2 (Nav2) 堆栈]
     - AMCL (定位发布 map -> odom)
     - Global/Local Costmap (3D点云投影障碍物避障)
     - SmacPlannerHybrid (路径全局规划)
     - MPPI Controller (局部轨迹跟踪优化)
     - BT Navigator (导航行为树与打点任务管理)
                             |
                         /cmd_vel
                             |
              [Gazebo 仿真小车底层驱动执行]
```

---

## 2. 坐标系 (TF 树)

严格遵循 ROS 2 单向树形无环结构：
```
map (全局静态地图坐标系)
 └── odom (里程计坐标系，由 AMCL 维护 map -> odom)
      └── lidar_odom (由 static_transform_publisher 连接，精确补偿雷达对地离地高度 z=0.47m)
           └── base_link (由 FAST-LIO 实时高频计算发布高精度位姿)
                ├── laser_link (URDF 固定连接)
                ├── livox_frame (MID-360 传感器硬件坐标系，水平平放安装)
                └── 驱动轮与转向悬挂立柱、轮毂组件 (robot_state_publisher 完整连接)
```

---

## 3. 快速启动指南

### 3.1 环境加载
每次打开新终端，运行以下命令加载环境变量：
```bash
source /home/haha_hua/small_car/setup_env.sh
```

### 3.2 启动仿真与完整导航栈
#### 选项 A：带可视化界面（推荐有桌面环境时使用）
```bash
ros2 launch ranger_nav gazebo_navigation.launch.py gui:=true use_rviz:=true
```

#### 选项 B：无头模式（Headless，适用于远程终端/服务器）
```bash
ros2 launch ranger_nav gazebo_navigation.launch.py gui:=false use_rviz:=false
```

启动时序说明：
- `0s~3s`：启动 Gazebo 物理仿真环境、模型描述发布器与 ROS-Gazebo 桥接器。
- `3s~5s`：在原点 `(2.0, 2.0)` 生成 Ranger Mini V3 小车。
- `5s~10s`：启动 MID-360 感知节点（FAST-LIO 里程计、点云地面分割、LaserScan 转换器）。
- `10s`：自动激活 Nav2 导航生命周期各节点（AMCL、Planner、Controller、BT Navigator）。

---

## 4. 打点导航交互与自动化测试

### 4.1 RViz2 交互式手动打点导航
在 RViz2 界面上方工具栏中：
1. 点击 **2D Goal Pose** 按钮。
2. 在地图上任意可通行区域点击并拖拽设定小车的目标位置与航向角。
3. 小车即会自动规划出平滑轨迹并执行避障移动至目标点。

### 4.2 自动化脚本打点导航（Waypoint Navigation）
新开终端运行以下脚本：

#### (1) 发送单点目标（例如从当前点前进到目标点 `x=4.5, y=2.0, yaw=0.0`）：
```bash
source /home/haha_hua/small_car/setup_env.sh
ros2 run ranger_nav send_goals.py --goal 4.5 2.0 0.0
```

#### (2) 自动化执行多航点巡航（预设 3 个打点路径）：
```bash
source /home/haha_hua/small_car/setup_env.sh
ros2 run ranger_nav send_goals.py
```

执行完成后，轨迹和验证结果会自动输出到：
- 机器可读指标：`/home/haha_hua/small_car/logs/verification.json`
- 详细里程轨迹：`/home/haha_hua/small_car/logs/odom_trace.csv`

---

## 5. 核心修改与关键配置文件

1. **MID-360 传感器仿真模型**：
   - 模型 SDF：`urdf/ranger_mini_v3_gazebo.sdf`（配置 MID-360 32线 3D点云与 100Hz 6轴 IMU 插件）。
   - 模型 URDF：`urdf/ranger_mini_v3_gazebo.urdf`（定义 `livox_frame` 几何连接）。
2. **感知与里程计配置**：
   - FAST-LIO 参数：`config/fastlio_mid360.yaml`（`lidar_type: 5` 适配标准 XYZI 点云）。
   - 地面分割参数：`config/segmentation.yaml`（`r_min: 0.2`, `r_max: 30.0`, 滤除地面点保留障碍物）。
   - 感知集成 Launch：`launch/mid360_perception.launch.py`。
3. **Nav2 与中间件配置**：
   - 导航主 Launch：`launch/gazebo_navigation.launch.py`（直连 `/cmd_vel`，分步延时启动保时序）。
   - 数据中继适配：`scripts/odom_relay.py`（frame_id 对齐，FAST-LIO 里程计接力）。

---

## 6. 实车硬件适配与完整使用教程（AgileX RANGER MINI 3.0 + Livox Mid-360）

实车与仿真完全解耦共存，已针对实测车体（**长 `0.82m` × 宽 `0.60m` × 高 `0.42m`**，雷达距车头 `0.20m` 即 `lidar_x=0.21m`、左右居中）完成全链路标定：

### 6.1 硬件参数与配置文件
- **Livox Mid-360 驱动配置**：`config/MID360_config.json`（主机 IP `192.168.1.50`，雷达 IP `192.168.1.113`）。
- **实车 URDF**：`urdf/ranger_mini_v3_real.urdf`（默认 `lidar_joint` 外参 `xyz="0.21 0 0.20"`，`lidar_z_offset=0.42`）。
- **实车感知与导航配置**：
  - `config/fastlio_mid360_real.yaml`：3D 激光惯性里程计（`lidar_type: 1`）。
  - `config/segmentation_real.yaml`：地面分割 + `82×60cm` 矩形车身精准自滤除（`r_min: 0.22m`）。
  - `config/nav2_params_real.yaml`：`SmacPlanner2D` 全局规划 + `RotationShimController`（大角度原地自转对齐）+ `MPPIController`（`Ackermann` `min_turning_r: 0.48m` 匹配实车双阿克曼转向）。
  - `config/navigate_to_pose_real_replan.xml`：路线1 事件触发重规划行为树（`5Hz TruncatePathLocal 4.5m + IsPathInscribedValid` 与 `SmacPlanner2D` 同口径 `cost<=252` 校验 + `PathExpiringTimer 10s + GlobalUpdatedGoal`，仅前方路径被实际封锁/目标更新/过期才换路，无障碍零打断，并保留 13/13 窄道安全恢复）。

### 6.2 实车标准操作步骤

1. **硬件连接与 CAN / 网口准备**：
   ```bash
   cd /home/haha_hua/small_car
   ./setup_hardware.sh                  # 检查 can0 与有线网口 192.168.1.50 状态
   ./setup_hardware.sh --can            # 若 can0 未启动，初始化 can0 (bitrate=500000)
   ```
   确认遥控器已开机并拨至 **CAN 指令控制模式**（`SWB=上拨`、`SWC=上拨` 解除驻车），上电启动前保持小车静止 **2~3 秒** 以完成 IMU 水平初始化。

2. **模式一：边建图边自主导航（未知环境直接跑）**：
   ```bash
   /home/haha_hua/small_car/kill_all.sh
   source /home/haha_hua/small_car/setup_env.sh
   ros2 launch ranger_nav real_mapping.launch.py navigation:=true
   ```
   待 RViz2 自动弹出后，点击顶部工具栏 **`Nav2 Goal`**（或 `2D Goal Pose`）在地图上点击拖拽即可自主避障前往目标点。
   - **自动录包分析**：`real_mapping.launch.py` 默认开启 `record_bag:=true`，会在 `/home/haha_hua/small_car/bags/real_mapping_<时间戳>` 自动录制核心传感器、TF、感知与 Nav2 规划/控制/日志话题，并更新软链接 `/home/haha_hua/small_car/bags/latest`；如需关闭可加 `record_bag:=false`。结束时用 `Ctrl+C` 或 `./kill_all.sh` 会自动先 `SIGINT` 安全落盘再退出，离线可直接回放分析：
     ```bash
     source /home/haha_hua/small_car/setup_env.sh
     ros2 bag info /home/haha_hua/small_car/bags/latest
     ros2 bag play /home/haha_hua/small_car/bags/latest
     ```

3. **（可选）保存建好的 3D + 2D 地图**：
   在建图终端保持运行的情况下，新开一个终端执行：
   ```bash
   source /home/haha_hua/small_car/setup_env.sh
   ros2 run ranger_nav save_map.py
   ```
   地图将自动保存至 `ros2_ws/src/ranger_nav/maps/ranger_map.{pcd,yaml,pgm}`。

4. **模式二：加载已有地图做纯定位自主导航（3D ICP 精定位 + Nav2）**：
   ```bash
   /home/haha_hua/small_car/kill_all.sh
   source /home/haha_hua/small_car/setup_env.sh
   ros2 launch ranger_nav real_icp_navigation.launch.py
   ```
   若小车开机摆放位置与建图起点不同，可在 RViz2 点击 **`2D Pose Estimate`** 给定初始粗略位姿，ICP 会自动收敛对齐。

5. **结束运行与一键清理**：
   每次切换模式或结束测试后，运行：
   ```bash
   /home/haha_hua/small_car/kill_all.sh
   ```
