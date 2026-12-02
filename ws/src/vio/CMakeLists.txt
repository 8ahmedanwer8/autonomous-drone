cmake_minimum_required(VERSION 3.16)
project(vio)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)

# The estimator runs offline on recorded data, so it has no ROS dependencies.
add_library(vio_core src/euroc.cpp)
target_include_directories(vio_core PUBLIC include)
target_link_libraries(vio_core Eigen3::Eigen)

add_executable(dead_reckoning src/dead_reckoning.cpp)
target_link_libraries(dead_reckoning vio_core)

install(TARGETS dead_reckoning DESTINATION lib/${PROJECT_NAME})

ament_package()
