cmake_minimum_required(VERSION 3.8)
project(P7_px4_fastlio_bridge)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ros2top REQUIRED)  # ros2top node monitor (header-only)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(px4_odometry_bridge src/px4_odometry_bridge.cpp)
target_link_libraries(px4_odometry_bridge Eigen3::Eigen)
ament_target_dependencies(px4_odometry_bridge
  rclcpp
  nav_msgs
  geometry_msgs
  px4_msgs
  tf2_ros
)

# ros2top registration (CPU/RAM/GPU monitoring)
target_link_libraries(px4_odometry_bridge ros2top::ros2top)

install(TARGETS px4_odometry_bridge
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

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

ament_package()
