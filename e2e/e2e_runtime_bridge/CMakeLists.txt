cmake_minimum_required(VERSION 3.16)
project(e2e_runtime_bridge LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Threads REQUIRED)
find_package(ZLIB REQUIRED)
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)

set(E2E_PROTO_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../e2e_proto/include")

add_library(${PROJECT_NAME}_core STATIC
  src/runtime_bridge.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${E2E_PROTO_INCLUDE_DIR}>
  $<INSTALL_INTERFACE:include>
)
target_compile_options(${PROJECT_NAME}_core PRIVATE -Wall -Wextra -Werror)
target_link_libraries(${PROJECT_NAME}_core PUBLIC Threads::Threads ZLIB::ZLIB)

if(ament_cmake_FOUND AND rclcpp_FOUND)
  find_package(nav_msgs REQUIRED)
  find_package(autoware_planning_msgs REQUIRED)
  find_package(std_msgs REQUIRED)

  add_executable(runtime_bridge_ros_node src/runtime_bridge_ros_node.cpp)
  target_compile_definitions(runtime_bridge_ros_node PRIVATE E2E_WITH_ROS2=1)
  target_link_libraries(runtime_bridge_ros_node PRIVATE ${PROJECT_NAME}_core)
  ament_target_dependencies(runtime_bridge_ros_node rclcpp nav_msgs autoware_planning_msgs std_msgs)

  install(TARGETS ${PROJECT_NAME}_core runtime_bridge_ros_node
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
  install(DIRECTORY include/ DESTINATION include)
  ament_package()
else()
  include(CTest)
  enable_testing()
  if(BUILD_TESTING)
    add_executable(test_runtime_bridge tests/test_runtime_bridge.cpp)
    target_compile_options(test_runtime_bridge PRIVATE -Wall -Wextra -Werror -O2)
    target_link_libraries(test_runtime_bridge PRIVATE ${PROJECT_NAME}_core)
    add_test(NAME test_runtime_bridge COMMAND test_runtime_bridge)
  endif()
endif()
