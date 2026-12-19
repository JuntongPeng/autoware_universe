cmake_minimum_required(VERSION 3.16)
project(e2e_proto LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ZLIB REQUIRED)
find_package(ament_cmake QUIET)

add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} INTERFACE ZLIB::ZLIB)

if(ament_cmake_FOUND)
  install(DIRECTORY include/ DESTINATION include)
  install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})
  ament_export_include_directories(include)
  ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
  ament_export_dependencies(ZLIB)
  ament_package()
else()
  include(CTest)
  enable_testing()
  if(BUILD_TESTING)
    add_executable(test_proto tests/test_proto.cpp)
    target_compile_options(test_proto PRIVATE -Wall -Wextra -Werror -O2)
    target_link_libraries(test_proto PRIVATE ${PROJECT_NAME})
    add_test(NAME test_proto COMMAND test_proto)
  endif()
endif()
