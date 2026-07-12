cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_control)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS Debug Release RelWithDebInfo MinSizeRel)
message(STATUS "${PROJECT_NAME}: CMAKE_BUILD_TYPE=${CMAKE_BUILD_TYPE}")

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  controller_interface
  franka_hw
  geometry_msgs
  hardware_interface
  pluginlib
  realtime_tools
  roscpp
  space_assembly_common
  space_assembly_msgs
  std_msgs
  xmlrpcpp
)

find_package(Eigen3 REQUIRED)
find_package(Franka REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}_controllers
  CATKIN_DEPENDS
    controller_interface
    franka_hw
    geometry_msgs
    hardware_interface
    pluginlib
    realtime_tools
    roscpp
    space_assembly_common
    space_assembly_msgs
    std_msgs
    xmlrpcpp
  DEPENDS Franka
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}_controllers
  src/classical_impedance_algorithm.cpp
  src/compliance_frame_adapter.cpp
  src/controller.cpp
  src/controller_core.cpp
  src/controller_profile.cpp
  src/controller_runtime.cpp
  src/controller_runtime_configuration.cpp
  src/controller_safety_configuration.cpp
  src/controller_startup_validation.cpp
  src/controller_status_publish_gate.cpp
  src/controller_state_machine.cpp
  src/franka_model.cpp
  src/hardware_safety_status_matcher.cpp
  src/impedance_algorithm_factory.cpp
  src/impedance_input_builder.cpp
  src/robot_health_gate.cpp
  src/se3_impedance_algorithm.cpp
  src/torque_safety_guard.cpp
  src/trajectory_command_mailbox.cpp
  src/trajectory_command_validator.cpp
)

target_compile_features(${PROJECT_NAME}_controllers PRIVATE cxx_std_17)
target_compile_definitions(${PROJECT_NAME}_controllers
  PRIVATE EIGEN_RUNTIME_NO_MALLOC
)

add_dependencies(${PROJECT_NAME}_controllers ${catkin_EXPORTED_TARGETS})

target_link_libraries(${PROJECT_NAME}_controllers
  ${catkin_LIBRARIES}
  Franka::Franka
)

if(CATKIN_ENABLE_TESTING)
  add_test(NAME controller_wrench_isolation_static_test
    COMMAND "${CMAKE_COMMAND}"
      "-DSOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}"
      -P "${CMAKE_CURRENT_SOURCE_DIR}/test/controller_wrench_isolation_test.cmake"
  )

  add_test(NAME controller_strategy_contract_static_test
    COMMAND "${CMAKE_COMMAND}"
      "-DSOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}"
      -P "${CMAKE_CURRENT_SOURCE_DIR}/test/controller_strategy_contract_test.cmake"
  )

  add_test(NAME controller_robot_profile_contract_static_test
    COMMAND "${CMAKE_COMMAND}"
      "-DSOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}"
      -P "${CMAKE_CURRENT_SOURCE_DIR}/test/controller_robot_profile_contract_test.cmake"
  )

  catkin_add_gtest(impedance_input_builder_test
    test/impedance_input_builder_test.cpp
  )
  if(TARGET impedance_input_builder_test)
    target_compile_features(impedance_input_builder_test PRIVATE cxx_std_17)
    target_compile_definitions(impedance_input_builder_test
      PRIVATE EIGEN_RUNTIME_NO_MALLOC
    )
    target_link_libraries(impedance_input_builder_test
      ${PROJECT_NAME}_controllers
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(controller_strategy_integration_test
    test/controller_strategy_integration_test.cpp
  )
  if(TARGET controller_strategy_integration_test)
    target_compile_features(controller_strategy_integration_test
      PRIVATE cxx_std_17
    )
    target_compile_definitions(controller_strategy_integration_test
      PRIVATE EIGEN_RUNTIME_NO_MALLOC
    )
    target_link_libraries(controller_strategy_integration_test
      ${PROJECT_NAME}_controllers
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(controller_runtime_configuration_test
    test/controller_runtime_configuration_test.cpp
  )
  if(TARGET controller_runtime_configuration_test)
    target_compile_features(controller_runtime_configuration_test
      PRIVATE cxx_std_17
    )
    target_link_libraries(controller_runtime_configuration_test
      ${PROJECT_NAME}_controllers
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(compliance_frame_adapter_test
    test/compliance_frame_adapter_test.cpp
    src/compliance_frame_adapter.cpp
  )
  if(TARGET compliance_frame_adapter_test)
    target_compile_features(compliance_frame_adapter_test PRIVATE cxx_std_17)
    target_compile_definitions(compliance_frame_adapter_test
      PRIVATE EIGEN_RUNTIME_NO_MALLOC
    )
  endif()

  catkin_add_gtest(controller_profile_test
    test/controller_profile_test.cpp
  )
  if(TARGET controller_profile_test)
    target_compile_features(controller_profile_test PRIVATE cxx_std_17)
    target_link_libraries(controller_profile_test
      ${PROJECT_NAME}_controllers
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(controller_startup_validation_test
    test/controller_startup_validation_test.cpp
    src/controller_startup_validation.cpp
  )
  if(TARGET controller_startup_validation_test)
    target_compile_features(controller_startup_validation_test
      PRIVATE cxx_std_17
    )
    target_link_libraries(controller_startup_validation_test
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(hardware_safety_status_matcher_test
    test/hardware_safety_status_matcher_test.cpp
    src/hardware_safety_status_matcher.cpp
  )
  if(TARGET hardware_safety_status_matcher_test)
    target_compile_features(hardware_safety_status_matcher_test
      PRIVATE cxx_std_17
    )
  endif()

  catkin_add_gtest(controller_safety_configuration_test
    test/controller_safety_configuration_test.cpp
  )
  if(TARGET controller_safety_configuration_test)
    target_compile_features(controller_safety_configuration_test
      PRIVATE cxx_std_17
    )
    target_link_libraries(controller_safety_configuration_test
      ${PROJECT_NAME}_controllers
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(impedance_algorithm_interface_test
    test/impedance_algorithm_interface_test.cpp
    src/classical_impedance_algorithm.cpp
    src/franka_model.cpp
    src/se3_impedance_algorithm.cpp
  )
  if(TARGET impedance_algorithm_interface_test)
    target_compile_features(impedance_algorithm_interface_test
      PRIVATE cxx_std_17
    )
    target_compile_definitions(impedance_algorithm_interface_test
      PRIVATE EIGEN_RUNTIME_NO_MALLOC
    )
    target_link_libraries(impedance_algorithm_interface_test
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(control_algorithm_test
    test/control_algorithm_test.cpp
    src/classical_impedance_algorithm.cpp
    src/franka_model.cpp
    src/se3_impedance_algorithm.cpp
  )
  if(TARGET control_algorithm_test)
    target_compile_features(control_algorithm_test PRIVATE cxx_std_17)
    target_compile_definitions(control_algorithm_test
      PRIVATE EIGEN_RUNTIME_NO_MALLOC
    )
    target_link_libraries(control_algorithm_test
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(robot_health_gate_test
    test/robot_health_gate_test.cpp
  )
  if(TARGET robot_health_gate_test)
    target_compile_features(robot_health_gate_test PRIVATE cxx_std_17)
    target_link_libraries(robot_health_gate_test
      ${PROJECT_NAME}_controllers
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(controller_status_publish_gate_test
    test/controller_status_publish_gate_test.cpp
    src/controller_status_publish_gate.cpp
  )
  if(TARGET controller_status_publish_gate_test)
    target_compile_features(controller_status_publish_gate_test
      PRIVATE cxx_std_17
    )
  endif()

  catkin_add_gtest(torque_safety_guard_test
    test/torque_safety_guard_test.cpp
  )
  if(TARGET torque_safety_guard_test)
    target_compile_features(torque_safety_guard_test PRIVATE cxx_std_17)
    target_link_libraries(torque_safety_guard_test
      ${PROJECT_NAME}_controllers
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(controller_state_test
    test/controller_state_test.cpp
  )
  if(TARGET controller_state_test)
    target_compile_features(controller_state_test PRIVATE cxx_std_17)
    target_link_libraries(controller_state_test
      ${PROJECT_NAME}_controllers
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(controller_core_test
    test/controller_core_test.cpp
  )
  if(TARGET controller_core_test)
    target_compile_features(controller_core_test PRIVATE cxx_std_17)
    target_link_libraries(controller_core_test
      ${PROJECT_NAME}_controllers
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(controller_integration_test
    test/controller_integration_test.cpp
    src/controller_core.cpp
    src/controller_state_machine.cpp
    src/torque_safety_guard.cpp
  )
  if(TARGET controller_integration_test)
    target_compile_features(controller_integration_test PRIVATE cxx_std_17)
    target_compile_definitions(controller_integration_test
      PRIVATE EIGEN_RUNTIME_NO_MALLOC
    )
    target_link_libraries(controller_integration_test
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(controller_runtime_api_test
    test/controller_runtime_api_test.cpp
  )
  if(TARGET controller_runtime_api_test)
    add_dependencies(controller_runtime_api_test ${catkin_EXPORTED_TARGETS})
    target_compile_features(controller_runtime_api_test PRIVATE cxx_std_17)
    target_link_libraries(controller_runtime_api_test
      ${PROJECT_NAME}_controllers
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(trajectory_command_validator_test
    test/trajectory_command_validator_test.cpp
  )
  if(TARGET trajectory_command_validator_test)
    add_dependencies(trajectory_command_validator_test
      ${catkin_EXPORTED_TARGETS}
    )
    target_compile_features(trajectory_command_validator_test
      PRIVATE cxx_std_17
    )
    target_link_libraries(trajectory_command_validator_test
      ${PROJECT_NAME}_controllers
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()

  catkin_add_gtest(trajectory_command_mailbox_test
    test/trajectory_command_mailbox_test.cpp
  )
  if(TARGET trajectory_command_mailbox_test)
    add_dependencies(trajectory_command_mailbox_test
      ${catkin_EXPORTED_TARGETS}
    )
    target_compile_features(trajectory_command_mailbox_test
      PRIVATE cxx_std_17
    )
    target_link_libraries(trajectory_command_mailbox_test
      ${PROJECT_NAME}_controllers
      ${catkin_LIBRARIES}
      Franka::Franka
    )
  endif()
endif()

install(TARGETS ${PROJECT_NAME}_controllers
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)

install(FILES space_assembly_control_plugins.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
