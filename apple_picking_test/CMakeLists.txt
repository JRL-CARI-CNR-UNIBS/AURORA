cmake_minimum_required(VERSION 3.8)
project(apple_picking_test)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE "Release")
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
  if(CMAKE_BUILD_TYPE MATCHES "Release")
    add_compile_options(-O3)
  endif()
endif()

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_definitions(EIGEN_MAX_ALIGN_BYTES=16)

find_package(ament_cmake REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(graph_core REQUIRED)
find_package(mirrt_star REQUIRED)

find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_collision_checker REQUIRED)
find_package(apple_msgs REQUIRED)

get_filename_component(AURORA_POINTCLOUD_RESULTS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../PointCloud_results" ABSOLUTE)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/pointcloud_results_dir.txt" "${AURORA_POINTCLOUD_RESULTS_DIR}\n")

# 1. Standalone offline example (no MoveIt / ROS services required)
add_executable(offline_mirrt_example src/offline_mirrt_example.cpp)
target_include_directories(offline_mirrt_example PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)
ament_target_dependencies(offline_mirrt_example PUBLIC
  ament_index_cpp
)
target_link_libraries(offline_mirrt_example PUBLIC
  graph_core::graph_core
  mirrt_star::mirrt_star
  yaml-cpp
)

# 2. End-to-end MoveIt 2 harvesting example (Algorithms 1 & 2)
add_executable(fruit_aware_harvesting_example src/fruit_aware_harvesting_example.cpp)
target_compile_definitions(fruit_aware_harvesting_example PRIVATE AURORA_POINTCLOUD_RESULTS_DIR="${AURORA_POINTCLOUD_RESULTS_DIR}")
target_include_directories(fruit_aware_harvesting_example PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)
ament_target_dependencies(fruit_aware_harvesting_example PUBLIC
  rclcpp
  rclcpp_action
  geometry_msgs
  shape_msgs
  moveit_core
  moveit_ros_planning
  moveit_msgs
  moveit_collision_checker
  apple_msgs
  ament_index_cpp
)
target_link_libraries(fruit_aware_harvesting_example PUBLIC
  graph_core::graph_core
  mirrt_star::mirrt_star
  yaml-cpp
)

# 3. Standalone MoveIt 2 apple target visualizer / scene loader
add_executable(visualize_apples src/visualize_apples.cpp)
target_compile_definitions(visualize_apples PRIVATE AURORA_POINTCLOUD_RESULTS_DIR="${AURORA_POINTCLOUD_RESULTS_DIR}")
target_include_directories(visualize_apples PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)
ament_target_dependencies(visualize_apples PUBLIC
  rclcpp
  geometry_msgs
  shape_msgs
  moveit_msgs
  ament_index_cpp
)
target_link_libraries(visualize_apples PUBLIC
  yaml-cpp
)

install(TARGETS offline_mirrt_example fruit_aware_harvesting_example visualize_apples
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES "${CMAKE_CURRENT_BINARY_DIR}/pointcloud_results_dir.txt"
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
