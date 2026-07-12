cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_msgs)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  std_msgs
)

add_message_files(
  FILES
  CartesianWaypoint.msg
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

if(CATKIN_ENABLE_TESTING)
  add_test(NAME ${PROJECT_NAME}_ft_wrench_message_contract_test
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/ft_wrench_message_contract_test.cmake
  )
  add_test(NAME ${PROJECT_NAME}_hardware_safety_status_service_contract_test
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/hardware_safety_status_service_contract_test.cmake
  )
endif()
