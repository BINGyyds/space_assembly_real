cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_msgs)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  std_msgs
)

add_message_files(
  FILES
  AdmittanceDiagnostics.msg
  CartesianWaypoint.msg
  BenchmarkStatus.msg
  ContactState.msg
  ControllerDiagnostics.msg
  ControllerStatus.msg
  FtWrenchStamped.msg
  PlannerStatus.msg
  ReferenceTrajectory.msg
  ReferenceTrajectoryPoint.msg
  TrajectoryCommand.msg
)

add_service_files(
  FILES
  HardwareSafetyStatus.srv
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs message_runtime std_msgs
)
