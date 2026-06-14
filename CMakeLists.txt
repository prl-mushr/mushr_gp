cmake_minimum_required(VERSION 3.10)
project(mushr_gp)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)

add_executable(planner_node src/planner.cpp)

ament_target_dependencies(planner_node
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  nav2_msgs
)

install(TARGETS planner_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY config launch mprim
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
