cmake_minimum_required(VERSION 3.16)
project(e2e_sensor_hub LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra -Werror)

find_package(ZLIB REQUIRED)
find_package(Threads REQUIRED)
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)

set(E2E_PROTO_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../e2e_proto/include")

add_library(${PROJECT_NAME}_core
  src/local_odom_integrator.cpp
  src/shm_ring.cpp
  src/sensor_hub.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${E2E_PROTO_INCLUDE_DIR}>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  ZLIB::ZLIB
  Threads::Threads
)
if(UNIX AND NOT APPLE)
  target_link_libraries(${PROJECT_NAME}_core PUBLIC rt)
endif()

if(ament_cmake_FOUND AND rclcpp_FOUND)
  find_package(e2e_proto REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(nav_msgs REQUIRED)
  find_package(geometry_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(tf2_ros REQUIRED)
  find_package(autoware_vehicle_msgs QUIET)
  find_package(radar_msgs QUIET)

  add_executable(${PROJECT_NAME}_node src/sensor_hub_ros_node.cpp)
  target_compile_definitions(${PROJECT_NAME}_node PRIVATE E2E_WITH_ROS2=1)
  target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_core)

  set(SENSOR_HUB_ROS_DEPS
    rclcpp
    e2e_proto
    sensor_msgs
    nav_msgs
    geometry_msgs
    std_msgs
    tf2_ros
  )
  if(autoware_vehicle_msgs_FOUND)
    target_compile_definitions(${PROJECT_NAME}_node PRIVATE E2E_WITH_AUTOWARE_VEHICLE_MSGS=1)
    list(APPEND SENSOR_HUB_ROS_DEPS autoware_vehicle_msgs)
  endif()
  if(radar_msgs_FOUND)
    target_compile_definitions(${PROJECT_NAME}_node PRIVATE E2E_WITH_RADAR_MSGS=1)
    list(APPEND SENSOR_HUB_ROS_DEPS radar_msgs)
  endif()

  ament_target_dependencies(${PROJECT_NAME}_node ${SENSOR_HUB_ROS_DEPS})

  if(BUILD_TESTING)
    enable_testing()
    add_executable(test_sensor_hub tests/test_sensor_hub.cpp)
    target_link_libraries(test_sensor_hub PRIVATE ${PROJECT_NAME}_core)
    add_test(NAME test_sensor_hub COMMAND test_sensor_hub)
  endif()

  install(TARGETS ${PROJECT_NAME}_core ${PROJECT_NAME}_node
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  install(DIRECTORY include/ DESTINATION include)
  ament_export_include_directories(include)
  ament_export_libraries(${PROJECT_NAME}_core)
  ament_package()
else()
  enable_testing()
  add_executable(test_sensor_hub tests/test_sensor_hub.cpp)
  target_link_libraries(test_sensor_hub PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME test_sensor_hub COMMAND test_sensor_hub)
endif()
