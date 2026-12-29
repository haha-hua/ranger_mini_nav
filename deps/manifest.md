# 外部依赖锁定与 Ubuntu 24.04 (ROS 2 Jazzy) 迁移清单

为避免把数百 MB 的第三方仓库和二进制构建产物塞进 Git，所有外部源码依赖均通过 **固定 commit + 精确补丁 + 一键脚本** 管理；本仓库克隆后运行 `./deps/bootstrap_deps.sh` 即可完整还原全部源码和本地修复。

## 1. 依赖锁定表

| 本地路径 | 上游仓库 | 锁定 Commit / Tag | 本地补丁 |
| --- | --- | --- | --- |
| `ugv_sdk`（同时写入 `.gitmodules`） | `https://github.com/agilexrobotics/ugv_sdk.git` | `f2704eacdc90357078cd93ec60aae08bb4baab35` | 无 |
| `third_party/patchwork-plusplus` | `https://github.com/url-kaist/patchwork-plusplus.git` | `3e6903a1d5537a4cc2ace897b0bbb98a92d6014c` (`v1.4.1`) | 无 |
| `third_party/Livox-SDK2` | `https://github.com/Livox-SDK/Livox-SDK2.git` | `c0796f04c143143899c87a773d9f6b7136453c0b` | 无 |
| `ref/pb_rm_simulation` | `https://github.com/LihanChen2004/pb_rm_simulation.git` | `457cae56c33e2eb407ad412608b02e2c2c716286` | `deps/patches/pb_rm_simulation.patch`（`icp_registration.cpp`、`ground_segmentation_node.cc`） |
| `ref/pb_rm_simulation/src/rm_driver/livox_ros_driver2` | `https://gitee.com/SMBU-POLARBEAR/livox_ros_driver2_humble.git` | `8cb0fa51e336bf8d89648a81ff1f54b98c625d28` | `deps/patches/livox_ros_driver2.patch`（`CMakeLists.txt`、`MID360_config.json`、`pub_handler.cpp`、`lddc.cpp`） |
| `ref/pb_rm_simulation/src/rm_localization/FAST_LIO` | `https://github.com/LihanChen2004/FAST_LIO.git` | `d43ba685e88e6da05178bdafde8d959cf00e0fad` | `deps/patches/FAST_LIO.patch`（`src/preprocess.cpp`） |
| `ref/pb_rm_simulation/src/rm_localization/point_lio` | `https://github.com/LihanChen2004/Point-LIO.git` | `580226ca0e76a122167cc729631c2005efa8f593` | 无 |
| `ref/pb_rm_simulation/src/rm_navigation/costmap_converter` | `https://github.com/rst-tu-dortmund/costmap_converter.git` | `9565858432664e9cfe0b3556e1809336c4ab06d4` (`0.1.2`) | 无 |

另外，原本地 `stash@{0}`（`wip-d435-camera`）已完整备份到 `deps/patches/stash_wip_d435_camera.patch`（涉及 `kill_all.sh`、`real_mapping.launch.py`、`real_navigation.launch.py`）。

## 2. 本仓库已追踪的关键资料

- `ros2_ws/src/ranger_nav/`（含全部 `config/`、`launch/`、`maps/`、`urdf/`、`worlds/`、`scripts/`、`src/`、`test/`）
- `ros2_ws/src/ranger_ros2/`
- `setup_env.sh`、`setup_hardware.sh`、`kill_all.sh`、`README.md`、`GROUNDSTATION_ADAPT.md`

## 3. 迁移到 Ubuntu 24.04 + ROS 2 Jazzy 的步骤与注意事项

```bash
git clone git@github.com:haha-hua/ranger_mini_nav.git small_car
cd small_car
git checkout feat/groundstation-adapt   # 或 master / v1.0.0-stable / feat/narrow-corridor-hybrid-nav
./deps/bootstrap_deps.sh
```

**不要迁移** `ros_nav2/`、`build/`、`install/`、`log/`、`ros2_ws/{build,install,log}/`——这些是 Ubuntu 22.04 + Humble 的编译产物。在 24.04 Jazzy 上需要注意：
1. `source /opt/ros/jazzy/setup.bash`，调整 `setup_env.sh`（去掉 22.04 专属的 `ros_nav2` 路径与 Python 3.10 路径，改用系统 `apt` 安装 `ros-jazzy-navigation2`、`ros-jazzy-nav2-bringup`、`ros-jazzy-slam-toolbox`、`ros-jazzy-rmw-cyclonedds-cpp` 等）。
2. **`behaviortree_cpp_v3` → `behaviortree_cpp` (v4)**：`ranger_nav/CMakeLists.txt`、`package.xml`、`is_path_inscribed_valid_bt_node.cpp` 和 BT XML 需要按 BT.CPP v4 接口做少量适配。
3. **Gazebo**：Fortress (`ign`) → Harmonic (`gz`)，`gazebo*.launch.py` 若需在 24.04 跑仿真需要对齐 `ros_gz_sim` / `ros_gz_bridge` 参数。
4. 先用 CMake 编译安装 `ugv_sdk` 与 `third_party/Livox-SDK2`，再按依赖顺序用 `colcon build` 编译 `ref/pb_rm_simulation` 里的 `livox_ros_driver2`、`FAST_LIO`、`icp_registration`、`linefit_ground_segmentation`、`linefit_ground_segmentation_ros`、`imu_complementary_filter`、`pointcloud_to_laserscan`、`fake_vel_transform` 以及 `ros2_ws/src/{ranger_ros2,ranger_nav}`。
5. `livox_ros_driver2` 的 Humble 补丁中如有接口差异，按 Jazzy 的 `rclcpp`/`tf2` 头文件微调即可。
