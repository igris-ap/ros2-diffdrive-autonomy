cmake_minimum_required(VERSION 3.8)
project(diffbot_estimation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Pure C++ library (no ROS): algorithms live here so GTest can exercise them directly.
add_library(${PROJECT_NAME} src/diff_drive_model.cpp src/ekf.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} Eigen3::Eigen)

# Thin ROS 2 wrapper.
add_executable(ekf_node src/ekf_node.cpp)
target_link_libraries(ekf_node ${PROJECT_NAME})
ament_target_dependencies(ekf_node rclcpp sensor_msgs nav_msgs geometry_msgs tf2_ros)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS ekf_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/evaluate.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(eigen3_cmake_module Eigen3)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_diff_drive_model test/test_diff_drive_model.cpp)
  target_link_libraries(test_diff_drive_model ${PROJECT_NAME})
  ament_add_gtest(test_ekf test/test_ekf.cpp)
  target_link_libraries(test_ekf ${PROJECT_NAME})
endif()

ament_package()
