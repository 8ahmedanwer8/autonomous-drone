cmake_minimum_required(VERSION 3.16)
project(offboard_control)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)

add_executable(waypoint_node src/waypoint_node.cpp)
ament_target_dependencies(waypoint_node rclcpp px4_msgs)

install(TARGETS waypoint_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
