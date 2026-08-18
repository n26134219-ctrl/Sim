

cmake_minimum_required(VERSION 3.5)
project(Robot)

# 尋找依賴套件
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

# 包含頭檔路徑
include_directories(
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${catkin_INCLUDE_DIRS}        # ROS 頭檔路徑
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

# 建立 Robot library
add_library(Robot SHARED Robot.cpp)

# 連結函式庫
target_link_libraries(Robot
  Manipulator
  ${catkin_LIBRARIES}           # ROS 函式庫
  ${OpenCV_LIBS}
)

# 設定 public include 目錄
target_include_directories(Robot PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
