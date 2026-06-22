cmake_minimum_required(VERSION 3.0.2)
project(on_orbit_msgs)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  sensor_msgs
  std_msgs
)

add_message_files(
  FILES
  ControllerDebug.msg
  ControlReference.msg
  ModeState.msg
  PlannerCommand.msg
  PlannerStatus.msg
  ReferenceTrajectory.msg
  ReferenceTrajectoryPoint.msg
)

add_service_files(
  FILES
  SelectController.srv
  SelectPlanner.srv
  SetMissionMode.srv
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
