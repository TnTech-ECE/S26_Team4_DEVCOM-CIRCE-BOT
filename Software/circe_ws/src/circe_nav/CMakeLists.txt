cmake_minimum_required(VERSION 3.8)
project(circe_nav)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(std_srvs REQUIRED)

# colcon passes no build type by default, which compiles without optimisation.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# Costmap layer for /terrain/grid (both costmaps; see src/terrain_layer.cpp).
add_library(circe_terrain_layer SHARED src/terrain_layer.cpp)
target_compile_features(circe_terrain_layer PUBLIC cxx_std_17)
ament_target_dependencies(circe_terrain_layer
  rclcpp nav2_costmap_2d nav_msgs pluginlib tf2 tf2_ros std_srvs)
pluginlib_export_plugin_description_file(nav2_costmap_2d terrain_layer_plugin.xml)
install(TARGETS circe_terrain_layer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Skip copyright and cpplint checks.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# Installed as executables so launch files and `ros2 run` can find them.
install(
  PROGRAMS
    scripts/cable_mission.py
    scripts/odom_watchdog.py
    scripts/scan_gate.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY launch config rviz maps
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
