cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_msgs)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  sensor_msgs
  std_msgs
)

add_message_files(
  FILES
  ContactState.msg
  ControllerStatus.msg
  PlannerCommand.msg
  PlannerStatus.msg
  ReferenceTrajectory.msg
  ReferenceTrajectoryPoint.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  sensor_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs message_runtime sensor_msgs std_msgs
)
