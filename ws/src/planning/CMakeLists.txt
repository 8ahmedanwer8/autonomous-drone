cmake_minimum_required(VERSION 3.16)
project(planning)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# The search itself has no ROS dependencies, so it can be unit-tested on its own later.
add_library(grid_planner src/grid_planner.cpp)
target_include_directories(grid_planner PUBLIC include)
target_link_libraries(grid_planner Eigen3::Eigen)

add_executable(planner_node src/planner_node.cpp)
target_link_libraries(planner_node grid_planner)
ament_target_dependencies(planner_node rclcpp px4_msgs sensor_msgs geometry_msgs nav_msgs std_msgs)

install(TARGETS planner_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
