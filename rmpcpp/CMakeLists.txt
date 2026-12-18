cmake_minimum_required(VERSION 3.8)
project(rmpcpp)

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)

# Header-only library
install(DIRECTORY include/
  DESTINATION include/
)

ament_export_include_directories(include)
ament_export_dependencies(eigen3_cmake_module Eigen3)
ament_package()
