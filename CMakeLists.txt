cmake_minimum_required(VERSION 3.8)

project(point_cloud_to_path)
set(PROJECT_DIR point_cloud_to_path)
set(PROJECT_NAMESPACE point_cloud_to_path)

# find package
find_package(Eigen3 REQUIRED)
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()

# get source files without ros
file(GLOB_RECURSE ${PROJECT_NAME}_src_files
  LIST_DIRECTORIES false
  RELATIVE "${CMAKE_CURRENT_SOURCE_DIR}"
  "src/**/*.cpp")

# create library
ament_auto_add_library(${PROJECT_NAME}_lib SHARED "${${PROJECT_NAME}_src_files}")
target_link_libraries(${PROJECT_NAME}_lib Eigen3::Eigen)

# set target properties
target_compile_features(${PROJECT_NAME}_lib PUBLIC c_std_99 cxx_std_17)
target_compile_options(${PROJECT_NAME}_lib PRIVATE -Wall -Wextra -Wpedantic -O2 -flto)

# install directories
install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}/)

# register components(ROS2)
rclcpp_components_register_node(${PROJECT_NAME}_lib
  PLUGIN "${PROJECT_NAMESPACE}::ros2::PointCloudToPathNode"
  EXECUTABLE "point_cloud_to_path_node")

# test
if(BUILD_TESTING)
  ament_auto_find_test_dependencies()
  ament_lint_auto_find_test_dependencies()
endif()

# package(ROS2)
ament_auto_package(USE_SCOPED_HEADER_INSTALL_DIR)
