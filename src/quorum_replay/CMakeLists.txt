cmake_minimum_required(VERSION 3.8)
# Jammy defaults to g++-11, which has no <expected>. Only takes effect on a clean configure.
set(CMAKE_CXX_COMPILER g++-12)
project(quorum_replay)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wshadow -Wconversion -Wsign-conversion
                      -Wnon-virtual-dtor -Werror)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(quorum_msgs REQUIRED)
find_package(quorum_common REQUIRED)
find_package(quorum_monitors REQUIRED)
find_package(quorum_arbiter REQUIRED)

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
  ament_add_gtest(test_level_changes test/test_level_changes.cpp)
  target_include_directories(test_level_changes PRIVATE include)
  target_link_libraries(test_level_changes quorum_arbiter::quorum_arbiter)
endif()

add_executable(replay src/replay.cpp)
target_include_directories(replay PRIVATE include)
target_link_libraries(replay quorum_common::quorum_common quorum_monitors::quorum_monitors
  quorum_arbiter::quorum_arbiter)
ament_target_dependencies(replay rclcpp rosbag2_cpp px4_msgs sensor_msgs quorum_msgs)

install(TARGETS replay
  DESTINATION lib/${PROJECT_NAME})

ament_package()
