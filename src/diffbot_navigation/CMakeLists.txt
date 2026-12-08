cmake_minimum_required(VERSION 3.8)
project(diffbot_navigation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Pure C++ planner + controller (no ROS): unit-tested directly.
add_library(grid_planner src/grid_planner.cpp src/pure_pursuit.cpp)
target_include_directories(grid_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

# Thin ROS 2 wrapper.
add_executable(planner_node src/planner_node.cpp)
target_link_libraries(planner_node grid_planner)
ament_target_dependencies(planner_node rclcpp nav_msgs geometry_msgs tf2 tf2_ros)

add_executable(controller_node src/controller_node.cpp)
target_link_libraries(controller_node grid_planner)
ament_target_dependencies(controller_node rclcpp nav_msgs geometry_msgs tf2 tf2_ros)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS grid_planner
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(TARGETS planner_node controller_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch rviz maps DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/mapping_tour.py DESTINATION lib/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_grid_planner test/test_grid_planner.cpp)
  target_link_libraries(test_grid_planner grid_planner)
  ament_add_gtest(test_pure_pursuit test/test_pure_pursuit.cpp)
  target_link_libraries(test_pure_pursuit grid_planner)
  # Integration test on the real saved map, checked against the true world geometry.
  ament_add_gtest(test_plan_on_room_map test/test_plan_on_room_map.cpp)
  target_link_libraries(test_plan_on_room_map grid_planner)
  target_compile_definitions(test_plan_on_room_map PRIVATE
    ROOM_MAP_DIR="${CMAKE_CURRENT_SOURCE_DIR}/maps")
  # End-to-end: full stack in Gazebo, goals checked against ground truth.
  # Default launch-test timeout is 60 s; startup + ~100 s mapping tour + three drives needs more.
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_navigation_launch.py TIMEOUT 360)
endif()

ament_package()
