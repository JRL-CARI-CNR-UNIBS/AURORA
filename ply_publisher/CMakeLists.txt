cmake_minimum_required(VERSION 3.8)
project(ply_publisher_pkg)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find standard ament and ROS 2 packages
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(octomap_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)

# Find Point Cloud Library (PCL)
find_package(PCL REQUIRED COMPONENTS common io filters kdtree search)

get_filename_component(AURORA_POINTCLOUD_RESULTS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../PointCloud_results" ABSOLUTE)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/pointcloud_results_dir.txt" "${AURORA_POINTCLOUD_RESULTS_DIR}\n")

# Add executables
add_executable(ply_publisher src/ply_publisher.cpp)
add_executable(octomap_to_planning_scene src/octomap_to_planning_scene.cpp)
target_compile_definitions(ply_publisher PRIVATE AURORA_POINTCLOUD_RESULTS_DIR="${AURORA_POINTCLOUD_RESULTS_DIR}")

# Include directories (PCL requires explicit includes)
target_include_directories(ply_publisher PUBLIC
  ${PCL_INCLUDE_DIRS}
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# Link libraries
target_link_libraries(ply_publisher ${PCL_LIBRARIES} yaml-cpp)
target_link_libraries(octomap_to_planning_scene yaml-cpp)

target_compile_features(ply_publisher PUBLIC c_std_99 cxx_std_17)

# Link ROS 2 ament dependencies
ament_target_dependencies(
  ply_publisher
  "rclcpp"
  "sensor_msgs"
  "pcl_conversions"
  "ament_index_cpp"
)

ament_target_dependencies(octomap_to_planning_scene
  rclcpp
  octomap_msgs
  moveit_msgs
  geometry_msgs
  ament_index_cpp
)

# Install rules
install(TARGETS
  ply_publisher
  octomap_to_planning_scene
  DESTINATION lib/${PROJECT_NAME}
)
# Install launch files
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/pointcloud_results_dir.txt"
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()