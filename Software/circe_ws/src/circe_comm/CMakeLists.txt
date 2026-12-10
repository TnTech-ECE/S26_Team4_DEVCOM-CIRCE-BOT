cmake_minimum_required(VERSION 3.8)
project(circe_comm)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# --- protobuf: proto/*.proto -> circe_comm/*_pb2.py ---
# /usr/bin first, on purpose. The generated code has to match the apt python3-protobuf
# the node runs with; a newer protoc elsewhere on PATH (~/.local/bin) writes code that
# runtime cannot import.
find_program(CIRCE_PROTOC protoc PATHS /usr/bin NO_DEFAULT_PATH)
if(NOT CIRCE_PROTOC)
  find_program(CIRCE_PROTOC protoc)
endif()
if(NOT CIRCE_PROTOC)
  message(FATAL_ERROR "protoc not found. Install it: sudo apt install protobuf-compiler")
endif()

set(PROTO_DIR "${CMAKE_CURRENT_SOURCE_DIR}/proto")
set(PROTO_PY_DIR "${CMAKE_CURRENT_BINARY_DIR}/proto_py")
set(PROTO_FILES "")
set(PROTO_PY_FILES "")
foreach(name CirceBot2CirceSoft CirceSoft2CirceBot)
  list(APPEND PROTO_FILES "${PROTO_DIR}/${name}.proto")
  list(APPEND PROTO_PY_FILES "${PROTO_PY_DIR}/${name}_pb2.py")
endforeach()

add_custom_command(
  OUTPUT ${PROTO_PY_FILES}
  COMMAND ${CMAKE_COMMAND} -E make_directory "${PROTO_PY_DIR}"
  COMMAND ${CIRCE_PROTOC} "--proto_path=${PROTO_DIR}" "--python_out=${PROTO_PY_DIR}" ${PROTO_FILES}
  DEPENDS ${PROTO_FILES}
  COMMENT "Generating protobuf Python modules with ${CIRCE_PROTOC}"
  VERBATIM)
add_custom_target(${PROJECT_NAME}_proto ALL DEPENDS ${PROTO_PY_FILES})

# Python module, plus the generated files next to it (see circe_comm/pb.py).
ament_python_install_package(${PROJECT_NAME})
install(FILES ${PROTO_PY_FILES} DESTINATION "${PYTHON_INSTALL_DIR}/${PROJECT_NAME}")

install(
  DIRECTORY launch proto
  DESTINATION share/${PROJECT_NAME}
)
install(FILES README.md DESTINATION share/${PROJECT_NAME})

install(
  PROGRAMS
    scripts/circebot_comm.py
    scripts/ground_echo.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Skip copyright and cpplint checks.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  # The teammate's files keep their own code style (double quotes, longer lines), so flake8
  # skips them; flake8_teammate below still checks them for real errors.
  set(TEAMMATE_FILES circe_comm/circebot_values_ros.py scripts/circebot_comm.py
    ground/circesoft_comm.py ground/circesoft_storage.py ground/circesoft_values.py
    ground/circesoft_keyboard.py ground/ping_logger.py ground/plot_link_stats.py)
  set(AMENT_LINT_AUTO_FILE_EXCLUDE ${TEAMMATE_FILES})
  ament_lint_auto_find_test_dependencies()
  ament_flake8(TESTNAME flake8_teammate
    CONFIG_FILE "${CMAKE_CURRENT_SOURCE_DIR}/test/flake8_teammate.ini" ${TEAMMATE_FILES})

  # The tests import the package from the source tree and the generated protobuf
  # modules from the build tree.
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(${PROJECT_NAME}_pytest test
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:${PROTO_PY_DIR}"
    TIMEOUT 120)
endif()

ament_package()
