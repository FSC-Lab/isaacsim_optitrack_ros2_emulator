cmake_minimum_required(VERSION 3.8)
project(isaacsim_optitrack_ros2_emulator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# fsc custom message
find_package(fsc_autopilot_ros2_msgs REQUIRED)

set(_ob_deps
    ament_cmake
    rclcpp
    std_msgs
    geometry_msgs
    fsc_autopilot_ros2_msgs
    rosidl_default_generators)

# export
ament_export_dependencies(${_ob_deps})

# add source files
add_subdirectory(src)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

# install launch file
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

# install config file
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
