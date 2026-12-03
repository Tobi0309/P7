cmake_minimum_required(VERSION 3.8)
project(P7_voxel_grid)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(octomap REQUIRED)

# Header-only. Users link octomap / sensor_msgs themselves if they include the headers that need them.
add_library(${PROJECT_NAME} INTERFACE)
target_compile_features(${PROJECT_NAME} INTERFACE cxx_std_17)
target_include_directories(${PROJECT_NAME} INTERFACE
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include>")

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
ament_export_targets(export_${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest QUIET)
  if(ament_cmake_gtest_FOUND)
    ament_add_gtest(test_voxel_grid test/test_voxel_grid.cpp)
    target_include_directories(test_voxel_grid PRIVATE ${OCTOMAP_INCLUDE_DIRS})
    target_link_libraries(test_voxel_grid ${PROJECT_NAME} ${OCTOMAP_LIBRARIES})
  endif()
endif()

ament_package()
