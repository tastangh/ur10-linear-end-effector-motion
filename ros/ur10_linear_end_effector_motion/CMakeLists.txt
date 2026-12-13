cmake_minimum_required(VERSION 3.0.2)
project(ur10_linear_motion)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(linear_motion_node src/linear_motion_node.cpp)
target_link_libraries(linear_motion_node ${catkin_LIBRARIES})
