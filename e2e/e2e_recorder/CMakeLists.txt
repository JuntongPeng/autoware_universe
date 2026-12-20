cmake_minimum_required(VERSION 3.16)
project(e2e_recorder LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_compile_options(-Wall -Wextra -Werror)

find_package(ZLIB REQUIRED)
find_package(Threads REQUIRED)
find_package(ament_cmake QUIET)
find_package(rclcpp QUIET)

add_library(${PROJECT_NAME}_core
  src/mcap_lite_writer.cpp
  src/ring_recorder.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME}_core PUBLIC
  ZLIB::ZLIB
  Threads::Threads
)

if(ament_cmake_FOUND AND rclcpp_FOUND)
  find_package(std_msgs REQUIRED)

  add_executable(${PROJECT_NAME}_node src/recorder_ros_node.cpp)
  target_compile_definitions(${PROJECT_NAME}_node PRIVATE E2E_WITH_ROS2=1)
  target_link_libraries(${PROJECT_NAME}_node ${PROJECT_NAME}_core)
  ament_target_dependencies(${PROJECT_NAME}_node rclcpp std_msgs)

  if(BUILD_TESTING)
    enable_testing()
    add_executable(test_recorder tests/test_recorder.cpp)
    target_link_libraries(test_recorder PRIVATE ${PROJECT_NAME}_core)
    add_test(NAME test_recorder COMMAND test_recorder)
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
  add_executable(test_recorder tests/test_recorder.cpp)
  target_link_libraries(test_recorder PRIVATE ${PROJECT_NAME}_core)
  add_test(NAME test_recorder COMMAND test_recorder)
endif()
