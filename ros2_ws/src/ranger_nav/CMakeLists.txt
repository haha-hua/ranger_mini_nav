cmake_minimum_required(VERSION 3.8)
project(ranger_nav)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config maps urdf worlds rviz meshes
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/sim_base_node.py
  scripts/send_goals.py
  scripts/odom_relay.py
  scripts/save_map.py
  scripts/goal_safe_projector.py
  scripts/obstacle_wall_accumulator.py
  scripts/pointcloud_ground_filter.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
