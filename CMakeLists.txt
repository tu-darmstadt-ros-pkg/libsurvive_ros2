# Copyright 2022 Andrew Symington
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in
# all copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL
# THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
# THE SOFTWARE.

# Declare the minimum cmake version
cmake_minimum_required(VERSION 3.10)

# Set the project name
project(libsurvive_ros2)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Set compile options
add_compile_options(-Wall -Wextra -Wpedantic)

# Find the core interface library
include(ExternalProject)
# The patch step can run again on an existing checkout (e.g. when the patch or this file
# changes), so it first restores the pristine file and then applies the patch; see patches/
# for what each patch fixes and why.
externalproject_add(libsurvive
  GIT_REPOSITORY https://github.com/cntools/libsurvive.git
  GIT_TAG 32cf62c52744fdc32003ef8169e8b81f6f31526b
  PATCH_COMMAND git checkout -- src/survive_process_gen2.c
        COMMAND git apply ${CMAKE_CURRENT_SOURCE_DIR}/patches/keep-locked-lighthouse-on-ootx.patch
  CMAKE_ARGS
    -DCMAKE_INSTALL_PREFIX=${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install
    -DCMAKE_BUILD_TYPE=Release
)

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Universally add this components includes
include_directories(include)

# Add the component
add_library(libsurvive_ros2_component SHARED
  src/component.cpp)
add_dependencies(libsurvive_ros2_component libsurvive)
target_include_directories(libsurvive_ros2_component PUBLIC
  ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/include
  ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/include/libsurvive
  ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/include/libsurvive/redist)
target_link_directories(libsurvive_ros2_component PUBLIC
  ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/lib)
target_link_libraries(libsurvive_ros2_component -lsurvive)
target_compile_definitions(libsurvive_ros2_component
  PRIVATE "COMPOSITION_BUILDING_DLL")
# Imported targets instead of ament_target_dependencies, which Lyrical no longer provides.
target_link_libraries(libsurvive_ros2_component
  rclcpp::rclcpp
  rclcpp_components::component
  ${diagnostic_msgs_TARGETS}
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  tf2::tf2
  tf2_ros::tf2_ros)
rclcpp_components_register_nodes(libsurvive_ros2_component "libsurvive_ros2::Component")

# Export the library path because the package installs libraries without exporting them
if(NOT WIN32)
  ament_environment_hooks(
    "${ament_cmake_package_templates_ENVIRONMENT_HOOK_LIBRARY_PATH}")
endif()

# Manually compose the component into a node
add_executable(libsurvive_ros2_node
  src/node.cpp)
target_link_libraries(libsurvive_ros2_node
  libsurvive_ros2_component)
target_link_libraries(libsurvive_ros2_node rclcpp::rclcpp)

# Offline replay tool (used by scripts/calibrate_from_recording.py), run as
# `ros2 run libsurvive_ros2 libsurvive_replay`
add_executable(libsurvive_replay src/replay.c)
add_dependencies(libsurvive_replay libsurvive)
target_include_directories(libsurvive_replay PRIVATE
  ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/include
  ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/include/libsurvive
  ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/include/libsurvive/redist)
target_link_directories(libsurvive_replay PRIVATE ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/lib)
target_link_libraries(libsurvive_replay -lsurvive)
install(TARGETS libsurvive_replay DESTINATION lib/${PROJECT_NAME})

# Install the offline calibration as `ros2 run libsurvive_ros2 calibrate_from_recording`
install(
  PROGRAMS
    scripts/calibrate_from_recording.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME calibrate_from_recording)

# Install libsurvive
install(
  DIRECTORY
    ${CMAKE_CURRENT_BINARY_DIR}/libsurvive-install/
  DESTINATION
    ${CMAKE_INSTALL_PREFIX}
)

# Install the component
install(
  TARGETS
    libsurvive_ros2_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

# Install the node
install(
  TARGETS
    libsurvive_ros2_node
  DESTINATION lib/${PROJECT_NAME})

# Install the shared things
install(
  DIRECTORY
    config
    launch
    rviz
  DESTINATION share/${PROJECT_NAME})

# Install the session recorder as `ros2 run libsurvive_ros2 record_session`
install(
  PROGRAMS
    scripts/record_session.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME record_session)

# Install the base station calibration helper as `ros2 run libsurvive_ros2 calibrate_lighthouses`
install(
  PROGRAMS
    scripts/calibrate_lighthouses.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME calibrate_lighthouses)

# Install the accuracy measurement tool as `ros2 run libsurvive_ros2 measure_accuracy`
install(
  PROGRAMS
    scripts/measure_accuracy.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME measure_accuracy)

# Install the tracker mount calibration as `ros2 run libsurvive_ros2 calibrate_tracker_mounts`
install(
  PROGRAMS
    scripts/calibrate_tracker_mounts.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME calibrate_tracker_mounts)

# Install the RViz calibration coverage guide as `ros2 run libsurvive_ros2 coverage_viz`
install(
  PROGRAMS
    scripts/coverage_viz.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME coverage_viz)

# Shared by record_session, calibrate_from_recording and calibrate_tracker_mounts, which import
# it from their own directory
install(
  FILES
    scripts/driver_flags.py
  DESTINATION lib/${PROJECT_NAME})

# For testing only
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_driver_flags test/test_driver_flags.py)
endif()

# Export all include directories and declare the package
ament_export_include_directories(include)
ament_package()

