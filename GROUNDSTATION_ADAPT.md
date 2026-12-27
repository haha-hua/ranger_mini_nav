# 地面站适配说明（`feat/groundstation-adapt`）

- **小车代码基线**：`v1.0.0-stable`（`cf7d2ff`，2026-11-27 `master` 稳定版本）
- **算法变更**：**零改动**（未修改 `ranger_nav` / `ranger_ros2` 任何算法、参数与 launch 文件）
- **地面站目录**：`/home/haha_hua/robot_groundstation`（已从旧版升级至 Gitee `RobotStation` `9933671`，并保留本地 `station/assets/{carm_meshes,base_trim.STL}`）
- **原版备份**：`/home/haha_hua/.gemini/antigravity/brain/ecbf54b1-18cf-4a1a-adc5-065ce7ba6607/scratch/robot_groundstation_backup_20261127`

## 话题与控制链对齐核查（`--profile real`）

| 能力 | 地面站 `profiles.json` | 小车 `v1.0.0-stable` | 说明 |
|---|---|---|---|
| 底盘速度 | `/cmd_vel` | `ranger_base` 订阅 `/cmd_vel` | 地面站上限 `0.6 m/s / 0.4 m/s(横移) / 0.9 rad/s`；底盘原生支持双阿克曼 + 横移/斜行 + 原地自转 |
| 里程计 | `/odom` | FAST-LIO / `odom_relay` 发布 `/odom` | 轮速里程计已隔离至 `/wheel_odom` |
| 栅格地图 | `/map`（`RELIABLE + TRANSIENT_LOCAL`） | `map_server` / `slam_toolbox` 发布 `/map`（同 QoS） | 已修复旧版 Agent 使用 `VOLATILE` 导致晚启动收不到地图的问题 |
| 全局路径 | `/plan` | Nav2 发布 `/plan` | 下发导航目标后有数据 |
| 2D 激光 | `/scan` | `pointcloud_to_laserscan` 发布 `/scan` | `sensor_data` QoS |
| 导航动作 | `/navigate_to_pose` | Nav2 `bt_navigator` | 键盘按下自动发送 `cmd.nav_cancel` 抢占；当前直调 `/navigate_to_pose`，不经过 `goal_safe_projector`（点到墙内时会直接报错而非自动吸附） |
| TF | `map -> base_link` | ICP（`map->odom`）+ FAST-LIO（`odom->base_link`） | 建图模式下由 `slam_toolbox` 发布 `map->odom` |
| 相机 | `/camera/camera/color/image_raw` | 外接 RealSense 后核对 | 若驱动提供 `/compressed` 话题，建议优先改用并加 `"compressed": true` |

## 地面站 Agent 已修复问题

1. **`/map` QoS 修复**：`bridge.py` 改为 `RELIABLE + TRANSIENT_LOCAL` 订阅（同时支持通过 `profiles.json` 的 `map_durability: "volatile"` 切回），并同步将 `agent/tools/{fake_map,grid_mapper,indoor_map}.py` 的 `/map` 发布者统一为 `TRANSIENT_LOCAL`。
2. **急停线程安全与清队列**：`cmd.estop` 改用线程安全事件通知 ROS spin 线程，优先清空队列中待发的旧控制/导航指令，再立即执行 `nav.cancel()` 和速度归零。
3. **Nav2 非阻塞检查与状态可见**：`NavClient.send()` 移除阻塞 ROS 线程 2s 的 `wait_for_server`，改为 `server_is_ready()`；`/api/health` 与 `state.nav` 新增 `nav_ready` / `ready` 字段反映 `bt_navigator` 是否真在线。
4. **控制脚本增强**：`~/station.sh` 支持 `start|stop|restart|status|log` 与 `STATION_TOKEN`、`PORT`、`STATION_PROFILE` 环境变量透传。

## 一键启停

```bash
# 1. 启动小车真机导航栈（二选一）
source ~/small_car/setup_env.sh
ros2 launch ranger_nav real_icp_navigation.launch.py   # 定位 + 导航
# 或：ros2 launch ranger_nav real_mapping.launch.py      # 在线建图

# 2. 启动地面站 Agent（如需跨公网鉴权，加上 STATION_TOKEN=你的随机串）
~/station.sh start
~/station.sh status
~/station.sh log
```

浏览器访问：本机 `http://localhost:8080`，远程 Tailscale `http://100.69.168.19:8080`（带令牌时加 `?token=...`）。
