cmake_minimum_required(VERSION 3.16)
project(mapping)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)  # OctoMap updates are slow without optimisation
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(octomap REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(mapping_node src/mapping_node.cpp)
target_include_directories(mapping_node PRIVATE ${OCTOMAP_INCLUDE_DIRS})
target_link_libraries(mapping_node ${OCTOMAP_LIBRARIES} Eigen3::Eigen)
ament_target_dependencies(mapping_node rclcpp px4_msgs sensor_msgs geometry_msgs std_srvs tf2_ros)

install(TARGETS mapping_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch rviz DESTINATION share/${PROJECT_NAME})

ament_package()
