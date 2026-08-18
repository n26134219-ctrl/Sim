cmake_minimum_required(VERSION 3.5)
project(Neck)

find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

find_package(Eigen3 REQUIRED)
include_directories(${EIGEN3_INCLUDE_DIRS})



add_library(Neck SHARED Neck.cpp)
target_link_libraries(Neck MotorUnion ${OpenCV_LIBS})
target_include_directories(Neck PUBLIC ${OpenCV_INCLUDE_DIRS})