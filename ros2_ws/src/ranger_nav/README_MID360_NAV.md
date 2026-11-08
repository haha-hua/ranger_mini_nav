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
