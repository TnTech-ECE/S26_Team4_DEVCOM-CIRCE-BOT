cmake_minimum_required(VERSION 3.8)
project(circe_error_codes)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# Python module (generated codes.py is committed; no build step).
ament_python_install_package(${PROJECT_NAME})

# C++ header for the Teensy firmware and any C++ node.
install(DIRECTORY include/ DESTINATION include)

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_package()
