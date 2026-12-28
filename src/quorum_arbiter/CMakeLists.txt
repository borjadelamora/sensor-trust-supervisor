cmake_minimum_required(VERSION 3.8)
# Jammy defaults to g++-11, which has no <expected>. Only takes effect on a clean configure.
set(CMAKE_CXX_COMPILER g++-12)
project(quorum_arbiter)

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
find_package(quorum_msgs REQUIRED)
find_package(quorum_common REQUIRED)

# Header-only, so that the replay can create the node as well
add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} INTERFACE quorum_common::quorum_common)
ament_target_dependencies(${PROJECT_NAME} INTERFACE rclcpp builtin_interfaces px4_msgs
  quorum_msgs)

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
  ament_add_gtest(test_vote test/test_vote.cpp)
  target_include_directories(test_vote PRIVATE include)

  ament_add_gtest(test_trust_state test/test_trust_state.cpp)
  target_include_directories(test_trust_state PRIVATE include)

  ament_add_gtest(test_inertial_clock test/test_inertial_clock.cpp)
  target_include_directories(test_inertial_clock PRIVATE include)

  ament_add_gtest(test_arbiter test/test_arbiter.cpp)
  target_include_directories(test_arbiter PRIVATE include)
  target_link_libraries(test_arbiter quorum_common::quorum_common)
endif()

add_executable(arbiter_node src/arbiter_node.cpp)
target_link_libraries(arbiter_node ${PROJECT_NAME})

install(TARGETS arbiter_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(quorum_common rclcpp builtin_interfaces px4_msgs quorum_msgs)

ament_package()
