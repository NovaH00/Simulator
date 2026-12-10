cmake_minimum_required(VERSION 3.0.2)
project(remote_bridge)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  sensor_msgs
  gazebo_msgs
  cv_bridge
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/remote_bridge.py
  scripts/remote_client.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
