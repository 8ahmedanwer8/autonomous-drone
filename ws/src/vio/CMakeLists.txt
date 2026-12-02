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
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs video calib3d features2d videoio)

# The estimator runs offline on recorded data, so it has no ROS dependencies.
add_library(vio_core src/euroc.cpp src/camera.cpp src/stereo_tracker.cpp src/msckf.cpp)
target_include_directories(vio_core PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vio_core Eigen3::Eigen ${OpenCV_LIBS})

add_executable(dead_reckoning src/dead_reckoning.cpp)
target_link_libraries(dead_reckoning vio_core)

add_executable(track_features src/track_features.cpp)
target_link_libraries(track_features vio_core)

add_executable(run_msckf src/run_msckf.cpp)
target_link_libraries(run_msckf vio_core)

install(TARGETS dead_reckoning track_features run_msckf DESTINATION lib/${PROJECT_NAME})

ament_package()
