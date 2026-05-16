cmake_minimum_required(VERSION 3.0.2)
project(inspection_robot)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf
  visualization_msgs
  message_filters
  pcl_ros
)

catkin_package()

install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
  FILES_MATCHING PATTERN "*.launch"
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
  FILES_MATCHING PATTERN "*.yaml"
)

install(DIRECTORY rviz/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/rviz
  FILES_MATCHING PATTERN "*.rviz"
)

include_directories(
  ${catkin_INCLUDE_DIRS}
)

# 创建ROS节点
add_executable(robot_control src/robot_control.cpp)
target_link_libraries(robot_control ${catkin_LIBRARIES})

add_executable(sensor_fusion src/sensor_fusion.cpp)
target_link_libraries(sensor_fusion ${catkin_LIBRARIES})


# Python脚本
catkin_install_python(PROGRAMS
  scripts/mapping_node.py
  scripts/path_planner.py
  scripts/vision_detector.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
