cmake_minimum_required(VERSION 3.8)
project(circe_gazebo)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# colcon passes no build type by default, which compiles without optimisation.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(circe_msgs REQUIRED)
find_package(circe_teensy REQUIRED)

# Cable spool simulator: circe_teensy's firmware (installed by that package) built for the
# host against the stand-ins in src/spool_sim/shim.
set(TEENSY_FIRMWARE "${circe_teensy_DIR}/../firmware_src")
add_executable(spool_sim
  src/spool_sim/spool_sim.cpp
  src/spool_sim/firmware_hal.cpp
  ${TEENSY_FIRMWARE}/src/spool.cpp
  ${TEENSY_FIRMWARE}/src/stepper.cpp)
target_include_directories(spool_sim PRIVATE
  src/spool_sim src/spool_sim/shim ${TEENSY_FIRMWARE}/include)
ament_target_dependencies(spool_sim rclcpp std_msgs nav_msgs sensor_msgs circe_msgs)
install(TARGETS spool_sim DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Skip copyright and cpplint checks.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY launch worlds config rviz
  DESTINATION share/${PROJECT_NAME}
)

# Installed as executables so launch files and `ros2 run` can find them.
install(
  PROGRAMS scripts/stop_sim.sh scripts/cable_viz.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
