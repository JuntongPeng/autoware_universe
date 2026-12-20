cmake_minimum_required(VERSION 3.16)
project(e2e_safety_supervisor LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ZLIB REQUIRED)
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)

set(E2E_PROTO_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../e2e_proto/include")

add_library(e2e_safety_supervisor SHARED
  src/safety_supervisor.cpp
  src/c_api.cpp
)
target_include_directories(e2e_safety_supervisor
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${E2E_PROTO_INCLUDE_DIR}>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(e2e_safety_supervisor PUBLIC ZLIB::ZLIB)
target_compile_options(e2e_safety_supervisor PRIVATE -Wall -Wextra -Werror)

if(ament_cmake_FOUND AND rclcpp_FOUND)
  find_package(autoware_adapi_v1_msgs REQUIRED)
  find_package(autoware_control_msgs REQUIRED)
  find_package(autoware_planning_msgs REQUIRED)
  find_package(autoware_vehicle_msgs REQUIRED)
  find_package(diagnostic_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(radar_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(tier4_system_msgs QUIET)

  add_executable(e2e_safety_supervisor_node src/safety_supervisor_ros_node.cpp)
  target_compile_definitions(e2e_safety_supervisor_node PRIVATE E2E_WITH_ROS2)
  target_link_libraries(e2e_safety_supervisor_node e2e_safety_supervisor)

  set(SAFETY_ROS_DEPS
    autoware_adapi_v1_msgs
    autoware_control_msgs
    autoware_planning_msgs
    autoware_vehicle_msgs
    diagnostic_msgs
    geometry_msgs
    nav_msgs
    radar_msgs
    rclcpp
    std_msgs
  )

  # Probe optional Autoware message/service headers so this package compiles cleanly
  # on both older Autoware Humble installs and newer autoware_universe checkouts.
  find_file(E2E_HAS_CONTROL_MODE_SRV
    NAMES autoware_vehicle_msgs/srv/control_mode_command.hpp
    PATHS ${autoware_vehicle_msgs_INCLUDE_DIRS}
    NO_DEFAULT_PATH)
  if(E2E_HAS_CONTROL_MODE_SRV)
    target_compile_definitions(e2e_safety_supervisor_node PRIVATE E2E_WITH_CONTROL_MODE_SRV=1)
  endif()

  if(tier4_system_msgs_FOUND)
    list(APPEND SAFETY_ROS_DEPS tier4_system_msgs)
    find_file(E2E_HAS_GATE_SRC_MSG
      NAMES tier4_system_msgs/msg/command_source_status.hpp
      PATHS ${tier4_system_msgs_INCLUDE_DIRS}
      NO_DEFAULT_PATH)
    find_file(E2E_HAS_GATE_SRC_SRV
      NAMES tier4_system_msgs/srv/change_command_source.hpp
      PATHS ${tier4_system_msgs_INCLUDE_DIRS}
      NO_DEFAULT_PATH)
    find_file(E2E_HAS_GATE_FLT_SRV
      NAMES tier4_system_msgs/srv/change_command_filter.hpp
      PATHS ${tier4_system_msgs_INCLUDE_DIRS}
      NO_DEFAULT_PATH)
    if(E2E_HAS_GATE_SRC_MSG AND E2E_HAS_GATE_SRC_SRV AND E2E_HAS_GATE_FLT_SRV)
      target_compile_definitions(e2e_safety_supervisor_node PRIVATE E2E_WITH_CONTROL_GATE_MSGS=1)
    endif()

    find_file(E2E_HAS_IN_LANE_STOP_MSG
      NAMES tier4_system_msgs/msg/in_lane_stop_trigger.hpp
      PATHS ${tier4_system_msgs_INCLUDE_DIRS}
      NO_DEFAULT_PATH)
    if(E2E_HAS_IN_LANE_STOP_MSG)
      target_compile_definitions(e2e_safety_supervisor_node PRIVATE E2E_WITH_IN_LANE_STOP_MSGS=1)
    endif()

    find_file(E2E_HAS_RELAY_SRV
      NAMES tier4_system_msgs/srv/change_topic_relay_control.hpp
      PATHS ${tier4_system_msgs_INCLUDE_DIRS}
      NO_DEFAULT_PATH)
    if(E2E_HAS_RELAY_SRV)
      target_compile_definitions(e2e_safety_supervisor_node PRIVATE E2E_WITH_RELAY_MSGS=1)
    endif()
  endif()

  ament_target_dependencies(e2e_safety_supervisor_node ${SAFETY_ROS_DEPS})
  target_compile_options(e2e_safety_supervisor_node PRIVATE -Wall -Wextra -Werror)

  if(BUILD_TESTING)
    enable_testing()
    add_executable(test_safety_supervisor tests/test_safety_supervisor.cpp)
    target_link_libraries(test_safety_supervisor PRIVATE e2e_safety_supervisor)
    target_compile_options(test_safety_supervisor PRIVATE -Wall -Wextra -Werror)
    add_test(NAME test_safety_supervisor COMMAND test_safety_supervisor)
  endif()

  install(TARGETS e2e_safety_supervisor e2e_safety_supervisor_node
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  install(DIRECTORY include/ DESTINATION include)
  ament_export_include_directories(include)
  ament_export_libraries(e2e_safety_supervisor)
  ament_package()
else()
  enable_testing()
  add_executable(test_safety_supervisor tests/test_safety_supervisor.cpp)
  target_link_libraries(test_safety_supervisor PRIVATE e2e_safety_supervisor)
  target_compile_options(test_safety_supervisor PRIVATE -Wall -Wextra -Werror)
  add_test(NAME test_safety_supervisor COMMAND test_safety_supervisor)

  install(TARGETS e2e_safety_supervisor LIBRARY DESTINATION lib)
  install(DIRECTORY include/ DESTINATION include)
endif()
