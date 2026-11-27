#!/bin/bash
# 一键彻底清理所有 ROS 2、Nav2、Gazebo 仿真和后台残留进程

echo ">>> 正在停止并清理所有 ROS 2 与 Gazebo 残留进程..."

# 0. 先向 ros2 bag record 发送 SIGINT 等待其落盘 metadata.yaml 与 .db3, 防止直接 kill -9 损坏录包
if pgrep -f "ros2 bag record" >/dev/null 2>&1; then
    echo ">>> 正在安全保存 rosbag 录制数据..."
    pkill -INT -f "ros2 bag record" 2>/dev/null || true
    for _ in $(seq 1 20); do
        pgrep -f "ros2 bag record" >/dev/null 2>&1 || break
        sleep 0.2
    done
fi

# 1. 停止 ROS 2 守护进程
ros2 daemon stop 2>/dev/null || true

# 2. 强力终止 Gazebo 仿真相关进程
pkill -9 -f "ign gazebo" 2>/dev/null || true
pkill -9 -f "ign-gazebo" 2>/dev/null || true
pkill -9 -f "ign" 2>/dev/null || true
pkill -9 -f "gz" 2>/dev/null || true
pkill -9 -f "parameter_bridge" 2>/dev/null || true
pkill -9 -f "ros_gz_sim" 2>/dev/null || true

# 3. 强力终止 Nav2 与 SLAM 相关进程
pkill -9 -f "nav2_" 2>/dev/null || true
pkill -9 -f "lifecycle_manager" 2>/dev/null || true
pkill -9 -f "planner_server" 2>/dev/null || true
pkill -9 -f "controller_server" 2>/dev/null || true
pkill -9 -f "bt_navigator" 2>/dev/null || true
pkill -9 -f "behavior_server" 2>/dev/null || true
pkill -9 -f "smoother_server" 2>/dev/null || true
pkill -9 -f "velocity_smoother" 2>/dev/null || true
pkill -9 -f "waypoint_follower" 2>/dev/null || true
pkill -9 -f "map_server" 2>/dev/null || true
pkill -9 -f "async_slam_toolbox_node" 2>/dev/null || true

# 4. 强力终止雷达驱动与感知定位进程
pkill -9 -f "livox_ros_driver2_node" 2>/dev/null || true
pkill -9 -f "ranger_base_node" 2>/dev/null || true
pkill -9 -f "fastlio_mapping" 2>/dev/null || true
pkill -9 -f "icp_registration_node" 2>/dev/null || true
pkill -9 -f "ground_segmentation_node" 2>/dev/null || true
pkill -9 -f "pointcloud_to_laserscan" 2>/dev/null || true
pkill -9 -f "complementary_filter" 2>/dev/null || true
pkill -9 -f "pcd_to_pointcloud" 2>/dev/null || true

# 5. 强力终止小车 URDF 与自定义脚本进程
pkill -9 -f "robot_state_publisher" 2>/dev/null || true
pkill -9 -f "joint_state_publisher" 2>/dev/null || true
pkill -9 -f "static_transform_publisher" 2>/dev/null || true
pkill -9 -f "tf2_ros" 2>/dev/null || true
pkill -9 -f "rviz2" 2>/dev/null || true
pkill -9 -f "odom_relay.py" 2>/dev/null || true
pkill -9 -f "goal_safe_projector.py" 2>/dev/null || true
pkill -9 -f "obstacle_wall_accumulator.py" 2>/dev/null || true
pkill -9 -f "pointcloud_ground_filter.py" 2>/dev/null || true
pkill -9 -f "sim_base_node.py" 2>/dev/null || true

# 6. 兜底清理所有 ros2 launch 进程
pkill -9 -f "ros2 launch" 2>/dev/null || true
pkill -9 -f "ros2-daemon" 2>/dev/null || true

# 清理强制终止可能遗留的 FastDDS 共享内存文件，防止后续 RPC 通信异常
find /dev/shm -maxdepth 1 -user "$USER" -name 'fastrtps_*' -delete 2>/dev/null || true

sleep 0.5

# 7. 检查确认 (仅检查当前用户)
REMAINING=$(ps -u "$USER" -o pid,comm,args | grep -E "ign|gz|ranger|livox|rviz|fastlio|slam|nav2|lifecycle_manager|ros2" | grep -v grep | wc -l)
if [ "$REMAINING" -eq 0 ]; then
    echo "✓ 清理完毕！所有 ROS 2、硬件驱动与 Gazebo 进程已彻底关闭，环境已完全重置。"
else
    echo "⚠ 注意：仍有 $REMAINING 个相关进程未退出，请检查："
    ps -u "$USER" -o pid,comm,args | grep -E "ign|gz|ranger|livox|rviz|fastlio|slam|nav2|lifecycle_manager|ros2" | grep -v grep
fi
