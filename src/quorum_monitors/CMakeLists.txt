cmake_minimum_required(VERSION 3.8)
# Jammy defaults to g++-11, which has no <expected>. Only takes effect on a clean configure.
set(CMAKE_CXX_COMPILER g++-12)
project(quorum_monitors)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion
                      -Wnon-virtual-dtor -Werror)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(quorum_msgs REQUIRED)
find_package(quorum_common REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

# Header-only, so that the replay can create the nodes as well
add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} INTERFACE quorum_common::quorum_common Eigen3::Eigen)
ament_target_dependencies(${PROJECT_NAME} INTERFACE rclcpp builtin_interfaces px4_msgs
  geometry_msgs std_msgs sensor_msgs quorum_msgs)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  # formatting is governed by .clang-format, not by uncrustify
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gnss_monitor test/test_gnss_monitor.cpp)
  target_include_directories(test_gnss_monitor PRIVATE include)
  # Eigen arrives as an imported target, which keeps its headers out of -Wconversion
  target_link_libraries(test_gnss_monitor quorum_common::quorum_common Eigen3::Eigen)

  ament_add_gtest(test_debounce test/test_debounce.cpp)
  target_include_directories(test_debounce PRIVATE include)

  ament_add_gtest(test_flow_monitor test/test_flow_monitor.cpp)
  target_include_directories(test_flow_monitor PRIVATE include)
  target_link_libraries(test_flow_monitor quorum_common::quorum_common Eigen3::Eigen)

  ament_add_gtest(test_camera_monitor test/test_camera_monitor.cpp)
  target_include_directories(test_camera_monitor PRIVATE include)
endif()

add_executable(gnss_monitor_node src/gnss_monitor_node.cpp)
target_link_libraries(gnss_monitor_node ${PROJECT_NAME})

add_executable(flow_monitor_node src/flow_monitor_node.cpp)
target_link_libraries(flow_monitor_node ${PROJECT_NAME})

add_executable(camera_monitor_node src/camera_monitor_node.cpp)
target_link_libraries(camera_monitor_node ${PROJECT_NAME})

install(TARGETS gnss_monitor_node flow_monitor_node camera_monitor_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(quorum_common eigen3_cmake_module Eigen3 rclcpp builtin_interfaces
  px4_msgs geometry_msgs std_msgs sensor_msgs quorum_msgs)

ament_package()
