cmake_minimum_required(VERSION 3.0.2)
project(on_orbit_planners)

find_package(catkin REQUIRED COMPONENTS
  franka_msgs
  geometry_msgs
  on_orbit_msgs
  roscpp
  sensor_msgs
  std_msgs
  toppra
)

find_package(yaml-cpp REQUIRED)
find_package(pinocchio REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS franka_msgs geometry_msgs on_orbit_msgs roscpp sensor_msgs std_msgs toppra
  DEPENDS pinocchio
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(on_orbit_planner_node
  src/command_target_resolution.cpp
  src/on_orbit_planner_node.cpp
  src/trajectory_planning_opti.cpp
  src/trajectory_planning_se3.cpp
)

add_dependencies(on_orbit_planner_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(on_orbit_planner_node ${catkin_LIBRARIES} yaml-cpp)

install(TARGETS on_orbit_planner_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
  PATTERN ".svn" EXCLUDE
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
