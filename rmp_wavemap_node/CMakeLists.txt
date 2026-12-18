cmake_minimum_required(VERSION 3.8)
project(rmp_wavemap_node)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(PCL REQUIRED)
find_package(rmp_msgs REQUIRED)
find_package(glog REQUIRED)
find_package(wavemap REQUIRED CONFIG)
# libstdc++ runs std::execution::par (obstacle filter) on TBB when TBB headers are
# installed; link it in that case. Without TBB the algorithm runs sequentially.
find_package(TBB QUIET)

add_executable(wavemap_node
  src/main.cpp
  src/wavemap_node.cpp
  src/obstacle_filter.cpp
  src/crop_map_operation.cpp
)
set_target_properties(wavemap_node PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
)
target_include_directories(wavemap_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${PCL_INCLUDE_DIRS}
)
ament_target_dependencies(wavemap_node
  rclcpp
  sensor_msgs
  geometry_msgs
  visualization_msgs
  tf2_ros
  tf2_geometry_msgs
  pcl_conversions
  rmp_msgs
  glog
  wavemap
)
target_link_libraries(wavemap_node
  Eigen3::Eigen
  ${PCL_LIBRARIES}
  glog::glog
  wavemap_core
  wavemap_io
  wavemap_pipeline
)
if(TBB_FOUND)
  target_link_libraries(wavemap_node TBB::tbb)
endif()

install(TARGETS wavemap_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
