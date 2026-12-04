cmake_minimum_required(VERSION 3.8)
project(ranger_nav)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav2_mppi_controller REQUIRED)
find_package(pluginlib REQUIRED)
find_package(behaviortree_cpp_v3 REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters kdtree search)

# Official KAIST Patchwork++ core library sources (third_party/patchwork-plusplus)
set(PATCHWORKPP_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../../../third_party/patchwork-plusplus/cpp")
add_library(patchworkpp_core STATIC
  "${PATCHWORKPP_ROOT}/common/src/plane_fit.cpp"
  "${PATCHWORKPP_ROOT}/patchworkpp/src/patchworkpp.cpp"
)
target_include_directories(patchworkpp_core PUBLIC
  "${PATCHWORKPP_ROOT}/common/include"
  "${PATCHWORKPP_ROOT}/patchworkpp/include"
  ${EIGEN3_INCLUDE_DIRS}
)
target_compile_options(patchworkpp_core PRIVATE -O3)

add_executable(mid360_patchwork_filter_node
  src/mid360_patchwork_filter_node.cpp
)
target_include_directories(mid360_patchwork_filter_node PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
target_compile_options(mid360_patchwork_filter_node PRIVATE -O3)
target_link_libraries(mid360_patchwork_filter_node
  patchworkpp_core
  ${PCL_LIBRARIES}
)
ament_target_dependencies(mid360_patchwork_filter_node
  rclcpp
  sensor_msgs
  geometry_msgs
  pcl_conversions
)

add_library(ranger_is_path_inscribed_valid_bt_node SHARED
  src/is_path_inscribed_valid_bt_node.cpp
)
target_compile_definitions(ranger_is_path_inscribed_valid_bt_node PRIVATE BT_PLUGIN_EXPORT)
ament_target_dependencies(ranger_is_path_inscribed_valid_bt_node
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  nav2_msgs
  nav2_costmap_2d
  behaviortree_cpp_v3
  tf2
  tf2_ros
  tf2_geometry_msgs
)

add_library(ranger_known_free_cleanup_layer SHARED
  src/known_free_cleanup_layer.cpp
  src/dynamic_obstacle_layer.cpp
)
ament_target_dependencies(ranger_known_free_cleanup_layer
  rclcpp
  nav2_costmap_2d
  pluginlib
)
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)

add_library(ranger_esdf_dynamic_critic SHARED
  src/esdf_dynamic_critic.cpp
)
target_include_directories(ranger_esdf_dynamic_critic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
target_compile_options(ranger_esdf_dynamic_critic PRIVATE -O3)
ament_target_dependencies(ranger_esdf_dynamic_critic
  rclcpp
  rclcpp_lifecycle
  sensor_msgs
  geometry_msgs
  nav_msgs
  nav2_costmap_2d
  nav2_mppi_controller
  pluginlib
  tf2
  tf2_ros
)
pluginlib_export_plugin_description_file(nav2_mppi_controller mppi_critics_plugins.xml)

install(TARGETS mid360_patchwork_filter_node
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS ranger_is_path_inscribed_valid_bt_node ranger_known_free_cleanup_layer ranger_esdf_dynamic_critic
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY launch config maps urdf worlds rviz meshes
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/sim_base_node.py
  scripts/send_goals.py
  scripts/odom_relay.py
  scripts/speed_governor.py
  scripts/dynamic_obstacle_predictor.py
  scripts/save_map.py
  scripts/goal_safe_projector.py
  scripts/obstacle_wall_accumulator.py
  scripts/pointcloud_ground_filter.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_is_path_inscribed_valid
    test/test_is_path_inscribed_valid.cpp
  )
  ament_target_dependencies(test_is_path_inscribed_valid
    rclcpp
    nav_msgs
    nav2_msgs
    nav2_costmap_2d
    behaviortree_cpp_v3
    tf2_ros
  )

  ament_add_gtest(test_esdf_dynamic_core
    test/test_esdf_dynamic_core.cpp
  )
  target_include_directories(test_esdf_dynamic_core PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_compile_options(test_esdf_dynamic_core PRIVATE -O3)
endif()

ament_package()
