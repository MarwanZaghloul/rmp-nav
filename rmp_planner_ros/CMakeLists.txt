cmake_minimum_required(VERSION 3.8)
project(rmp_planner_ros)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rmpcpp REQUIRED)
find_package(rmp_explore_planner REQUIRED)
find_package(rmp_msgs REQUIRED)

add_executable(rmp_planner_node
  src/main.cpp
  src/planner_server.cpp
  src/policy_visuals.cpp
)
set_target_properties(rmp_planner_node PROPERTIES
  CXX_STANDARD 17
  CXX_STANDARD_REQUIRED ON
)
target_include_directories(rmp_planner_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(rmp_planner_node Eigen3::Eigen)
ament_target_dependencies(rmp_planner_node
  rclcpp
  geometry_msgs
  nav_msgs
  visualization_msgs
  rcl_interfaces
  tf2_ros
  tf2_geometry_msgs
  rmpcpp
  rmp_explore_planner
  rmp_msgs
)

install(TARGETS rmp_planner_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
