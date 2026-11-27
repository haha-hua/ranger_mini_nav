#!/bin/bash
# Ranger Mini V3 + ROS 2 Humble (Ubuntu 22.04) environment
# Nav2 is deployed into a user-writable prefix because this account has no root
# privileges; all paths below are absolute so the script can be sourced from anywhere.

source /opt/ros/humble/setup.bash

export RANGER_ROOT=/home/haha_hua/small_car
export UGV_SDK_PREFIX=$RANGER_ROOT/ugv_sdk/install
export NAV2_PREFIX=$RANGER_ROOT/ros_nav2

export AMENT_PREFIX_PATH=$NAV2_PREFIX:$UGV_SDK_PREFIX:$AMENT_PREFIX_PATH
export CMAKE_PREFIX_PATH=$NAV2_PREFIX:$UGV_SDK_PREFIX:$CMAKE_PREFIX_PATH
export LD_LIBRARY_PATH=$NAV2_PREFIX/lib:$NAV2_PREFIX/opt/openvdb_vendor/lib:$UGV_SDK_PREFIX/lib:$LD_LIBRARY_PATH
export PYTHONPATH=$NAV2_PREFIX/local/lib/python3.10/dist-packages:$NAV2_PREFIX/lib/python3.10/site-packages:$PYTHONPATH
export PATH=$NAV2_PREFIX/bin:$PATH

# Keep DDS traffic isolated to this deployment and use a reliable middleware
# (rmw_cyclonedds_cpp avoids Humble rmw_fastrtps_cpp service-response timeouts
# in nav2 lifecycle_manager and /dev/shm leaks across forced restarts).
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}
export CYCLONEDDS_URI=${CYCLONEDDS_URI:-file://$RANGER_ROOT/ros2_ws/src/ranger_nav/config/cyclonedds_local.xml}

# Keep ROS logs inside the workspace (the home directory is not writable in
# this environment) and avoid writing __pycache__ into /opt/ros.
export ROS_HOME=$RANGER_ROOT/.ros
export ROS_LOG_DIR=$RANGER_ROOT/logs/ros
mkdir -p "$ROS_LOG_DIR" "$ROS_HOME" "$RANGER_ROOT/.gz_home"
export PYTHONDONTWRITEBYTECODE=1

if [ -f "$RANGER_ROOT/install/local_setup.bash" ]; then
  source "$RANGER_ROOT/install/local_setup.bash"
fi

if [ -f "$RANGER_ROOT/ros2_ws/install/local_setup.bash" ]; then
  source "$RANGER_ROOT/ros2_ws/install/local_setup.bash"
fi

# 快捷一键清理所有 ROS2 与 Gazebo 残留进程
alias killros="$RANGER_ROOT/kill_all.sh"
