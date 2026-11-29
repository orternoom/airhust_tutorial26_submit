cmake_minimum_required(VERSION 3.0.2)
project(task)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  mavros_msgs
  nav_msgs
  tf
  std_srvs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp mavros_msgs nav_msgs tf std_srvs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# 第一关：颜色识别
add_executable(task1 src/task1.cpp)
target_link_libraries(task1 ${catkin_LIBRARIES})

# 第二关：二维码识别
add_executable(task2 src/task2.cpp)
target_link_libraries(task2 ${catkin_LIBRARIES})

# 第三关：AprilTag 识别
add_executable(task3 src/task3.cpp)
target_link_libraries(task3 ${catkin_LIBRARIES})

# 第四关：文字识别（OCR）
add_executable(task4 src/task4.cpp)
target_link_libraries(task4 ${catkin_LIBRARIES})
