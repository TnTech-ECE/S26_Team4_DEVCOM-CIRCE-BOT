cmake_minimum_required(VERSION 3.8)
project(circe_perception)

# colcon passes no build type by default, which compiles without optimisation.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(circe_msgs REQUIRED)
find_package(std_srvs REQUIRED)

# C++ port of scripts/imu_fusion.py (which stays installed as the fallback).
add_executable(imu_fusion src/imu_fusion.cpp)
ament_target_dependencies(imu_fusion
  rclcpp sensor_msgs nav_msgs geometry_msgs tf2 tf2_ros)
# C++ port of scripts/terrain_node.py (fallback). No fused multiply-add: NumPy rounds
# each multiply and subtract separately, and the variance (z2/n - mean^2) cancels.
add_executable(terrain_node src/terrain_node.cpp)
target_compile_options(terrain_node PRIVATE -ffp-contract=off)
ament_target_dependencies(terrain_node
  rclcpp sensor_msgs nav_msgs geometry_msgs tf2 tf2_ros circe_msgs std_srvs)

install(TARGETS imu_fusion terrain_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Skip copyright and cpplint checks.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

# Installed as executables so launch files and `ros2 run` can find them.
install(
  PROGRAMS
    scripts/terrain_node.py
    scripts/scan_pitch_filter.py
    scripts/imu_fusion.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
