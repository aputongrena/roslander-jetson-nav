cmake_minimum_required(VERSION 2.8.3)
project(roslander_upgrade)

find_package(catkin REQUIRED COMPONENTS
  rospy
  geometry_msgs
  sensor_msgs
  std_srvs
)

catkin_package(
  CATKIN_DEPENDS rospy geometry_msgs sensor_msgs std_srvs
)

catkin_install_python(PROGRAMS
  scripts/heading_hold_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
