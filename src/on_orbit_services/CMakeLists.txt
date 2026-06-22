cmake_minimum_required(VERSION 3.0.2)
project(on_orbit_services)

find_package(catkin REQUIRED COMPONENTS
  controller_manager_msgs
  franka_msgs
  on_orbit_msgs
  rospy
  std_msgs
  std_srvs
)

catkin_package()

catkin_install_python(
  PROGRAMS
    scripts/on_orbit_supervisor.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

