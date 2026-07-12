cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_runtime)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  controller_manager_msgs
  franka_msgs
  geometry_msgs
  roscpp
  sensor_msgs
  space_assembly_common
  space_assembly_control
  space_assembly_msgs
  space_assembly_sensor
  std_msgs
  tf2_ros
  xmlrpcpp
)

find_package(Eigen3 REQUIRED)
find_package(Franka REQUIRED)
find_package(yaml-cpp REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES
    space_assembly_runtime_bringup
    space_assembly_runtime_collision
    space_assembly_runtime_contact
    space_assembly_runtime_joint_pose_calibration
    space_assembly_runtime_resolved_config
    space_assembly_runtime_trajectory
    space_assembly_runtime_recording
    space_assembly_runtime_watchdog
  CATKIN_DEPENDS
    controller_manager_msgs
    franka_msgs
    geometry_msgs
    roscpp
    sensor_msgs
    space_assembly_common
    space_assembly_control
    space_assembly_msgs
    space_assembly_sensor
    std_msgs
    tf2_ros
    xmlrpcpp
  DEPENDS Eigen3 Franka
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(space_assembly_runtime_trajectory
  src/trajectory/cartesian_trajectory_builder.cpp
  src/trajectory/cartesian_trajectory_primitive.cpp
  src/trajectory/circle_trajectory_primitive.cpp
  src/trajectory/decoupled_trajectory.cpp
  src/trajectory/profile_loader.cpp
  src/trajectory/spiral_trajectory_primitive.cpp
  src/trajectory/trajectory_primitive_utils.cpp
)

add_library(space_assembly_runtime_bringup
  src/bringup/franka_bringup_config.cpp
)

add_library(space_assembly_runtime_collision
  src/bringup/collision_profile.cpp
)

add_library(space_assembly_runtime_recording
  src/recording/recording_utils.cpp
)

add_library(space_assembly_runtime_contact
  src/contact_detector_policy.cpp
)

add_library(space_assembly_runtime_joint_pose_calibration
  src/joint_pose_calibrator_policy.cpp
)

add_library(space_assembly_runtime_watchdog
  src/controller_watchdog_policy.cpp
)

add_library(space_assembly_runtime_resolved_config
  src/resolved_config_summary.cpp
)

add_executable(cartesian_planner src/nodes/cartesian_planner.cpp)
add_executable(planner_command_sender src/nodes/planner_command_sender.cpp)
add_executable(contact_detector src/nodes/contact_detector.cpp)
add_executable(controller_watchdog src/nodes/controller_watchdog.cpp)
add_executable(robot_profile_static_tf_publisher
  src/nodes/robot_profile_static_tf_publisher.cpp
)
add_executable(experiment_recorder src/nodes/experiment_recorder.cpp)
add_executable(trajectory_tracking_recorder src/nodes/trajectory_tracking_recorder.cpp)
add_executable(reset_home src/tools/reset_home.cpp)
add_executable(set_franka_load src/tools/set_franka_load.cpp)
add_executable(ft_sensor_joint_pose_calibrator src/tools/ft_sensor_joint_pose_calibrator.cpp)
add_executable(print_resolved_config src/tools/print_resolved_config.cpp)

set(runtime_targets
  space_assembly_runtime_bringup
  space_assembly_runtime_collision
  space_assembly_runtime_contact
  space_assembly_runtime_joint_pose_calibration
  space_assembly_runtime_resolved_config
  space_assembly_runtime_trajectory
  space_assembly_runtime_recording
  space_assembly_runtime_watchdog
  cartesian_planner
  planner_command_sender
  contact_detector
  controller_watchdog
  robot_profile_static_tf_publisher
  experiment_recorder
  trajectory_tracking_recorder
  reset_home
  set_franka_load
  ft_sensor_joint_pose_calibrator
  print_resolved_config
)
foreach(target IN LISTS runtime_targets)
  if("${target}" STREQUAL "space_assembly_runtime_watchdog" OR
     "${target}" STREQUAL "space_assembly_runtime_contact" OR
     "${target}" STREQUAL "space_assembly_runtime_joint_pose_calibration" OR
     "${target}" STREQUAL "controller_watchdog")
    target_compile_features(${target} PRIVATE cxx_std_14)
  else()
    target_compile_features(${target} PRIVATE cxx_std_17)
  endif()
  add_dependencies(${target} ${catkin_EXPORTED_TARGETS})
endforeach()

target_link_libraries(space_assembly_runtime_trajectory ${catkin_LIBRARIES} yaml-cpp)
target_link_libraries(space_assembly_runtime_bringup ${catkin_LIBRARIES})
target_link_libraries(space_assembly_runtime_collision ${catkin_LIBRARIES})
target_link_libraries(space_assembly_runtime_recording ${catkin_LIBRARIES})
target_link_libraries(space_assembly_runtime_contact ${catkin_LIBRARIES})
target_link_libraries(space_assembly_runtime_joint_pose_calibration
  ${catkin_LIBRARIES}
)
target_link_libraries(space_assembly_runtime_watchdog ${catkin_LIBRARIES})
target_link_libraries(space_assembly_runtime_resolved_config ${catkin_LIBRARIES})
target_link_libraries(cartesian_planner space_assembly_runtime_trajectory ${catkin_LIBRARIES} yaml-cpp)
target_link_libraries(planner_command_sender ${catkin_LIBRARIES} yaml-cpp)
target_link_libraries(contact_detector
  space_assembly_runtime_contact
  ${catkin_LIBRARIES}
)
target_link_libraries(controller_watchdog
  space_assembly_runtime_watchdog
  ${catkin_LIBRARIES}
)
target_link_libraries(robot_profile_static_tf_publisher ${catkin_LIBRARIES})
target_link_libraries(experiment_recorder space_assembly_runtime_recording ${catkin_LIBRARIES})
target_link_libraries(trajectory_tracking_recorder space_assembly_runtime_recording ${catkin_LIBRARIES})
target_link_libraries(reset_home ${catkin_LIBRARIES} Franka::Franka)
target_link_libraries(set_franka_load
  space_assembly_runtime_bringup
  space_assembly_runtime_collision
  ${catkin_LIBRARIES}
)
target_link_libraries(ft_sensor_joint_pose_calibrator
  space_assembly_runtime_joint_pose_calibration
  space_assembly_runtime_recording
  ${catkin_LIBRARIES}
  Franka::Franka
)
target_link_libraries(print_resolved_config
  space_assembly_control_controllers
  space_assembly_runtime_collision
  space_assembly_runtime_resolved_config
  ${catkin_LIBRARIES}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(recording_profile_test
    test/recording_profile_test.cpp
  )
  if(TARGET recording_profile_test)
    target_compile_features(recording_profile_test PRIVATE cxx_std_17)
    target_link_libraries(recording_profile_test ${catkin_LIBRARIES})
  endif()

  add_test(NAME space_assembly_runtime_robot_profile_consumer_contract_test
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/robot_profile_consumer_contract_test.cmake
  )

  add_test(NAME joint_pose_calibrator_control_period_contract_test
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/joint_pose_calibrator_control_period_contract_test.cmake
  )

  add_test(NAME hardware_safety_startup_contract_test
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/hardware_safety_startup_contract_test.cmake
  )

  add_test(NAME print_resolved_config_contract_test
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/print_resolved_config_contract_test.cmake
  )

  catkin_add_gtest(resolved_config_summary_test
    test/resolved_config_summary_test.cpp
  )
  if(TARGET resolved_config_summary_test)
    target_compile_features(resolved_config_summary_test PRIVATE cxx_std_17)
    target_link_libraries(resolved_config_summary_test
      space_assembly_runtime_resolved_config
    )
  endif()

  catkin_add_gtest(franka_bringup_config_test
    test/franka_bringup_config_test.cpp
  )
  if(TARGET franka_bringup_config_test)
    target_compile_features(franka_bringup_config_test PRIVATE cxx_std_17)
    target_link_libraries(franka_bringup_config_test
      space_assembly_runtime_bringup
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(collision_profile_test
    test/collision_profile_test.cpp
  )
  if(TARGET collision_profile_test)
    target_compile_features(collision_profile_test PRIVATE cxx_std_17)
    target_link_libraries(collision_profile_test
      space_assembly_runtime_collision
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(controller_watchdog_policy_test
    test/controller_watchdog_test.cpp
  )
  if(TARGET controller_watchdog_policy_test)
    target_compile_features(controller_watchdog_policy_test PRIVATE cxx_std_14)
    target_link_libraries(controller_watchdog_policy_test
      space_assembly_runtime_watchdog
    )
  endif()

  find_package(rostest REQUIRED)
  add_rostest_gtest(controller_watchdog_rostest
    test/controller_watchdog.test
    test/controller_watchdog_test.cpp
  )
  if(TARGET controller_watchdog_rostest)
    target_compile_definitions(controller_watchdog_rostest
      PRIVATE SPACE_ASSEMBLY_RUNTIME_ROSTEST
    )
    target_compile_features(controller_watchdog_rostest PRIVATE cxx_std_14)
    add_dependencies(controller_watchdog_rostest
      controller_watchdog
      ${catkin_EXPORTED_TARGETS}
    )
    target_link_libraries(controller_watchdog_rostest
      ${catkin_LIBRARIES}
    )
  endif()

  add_rostest_gtest(robot_profile_static_tf_rostest
    test/robot_profile_static_tf.test
    test/robot_profile_static_tf_test.cpp
  )
  if(TARGET robot_profile_static_tf_rostest)
    target_compile_features(robot_profile_static_tf_rostest PRIVATE cxx_std_17)
    add_dependencies(robot_profile_static_tf_rostest
      robot_profile_static_tf_publisher
      ${catkin_EXPORTED_TARGETS}
    )
    target_link_libraries(robot_profile_static_tf_rostest
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(space_assembly_runtime_trajectory_test
    test/trajectory_test.cpp
  )
  if(TARGET space_assembly_runtime_trajectory_test)
    target_compile_features(space_assembly_runtime_trajectory_test PRIVATE cxx_std_17)
    target_link_libraries(space_assembly_runtime_trajectory_test
      space_assembly_runtime_trajectory
      ${catkin_LIBRARIES}
      yaml-cpp
    )
  endif()

  catkin_add_gtest(space_assembly_runtime_recording_test
    test/recording_test.cpp
  )
  if(TARGET space_assembly_runtime_recording_test)
    target_compile_features(space_assembly_runtime_recording_test PRIVATE cxx_std_17)
    add_dependencies(space_assembly_runtime_recording_test
      ${catkin_EXPORTED_TARGETS}
    )
    target_link_libraries(space_assembly_runtime_recording_test
      space_assembly_runtime_recording
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(contact_detector_policy_test
    test/contact_detector_policy_test.cpp
  )
  if(TARGET contact_detector_policy_test)
    target_compile_features(contact_detector_policy_test PRIVATE cxx_std_14)
    target_link_libraries(contact_detector_policy_test
      space_assembly_runtime_contact
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(joint_pose_calibrator_policy_test
    test/joint_pose_calibrator_policy_test.cpp
  )
  if(TARGET joint_pose_calibrator_policy_test)
    target_compile_features(joint_pose_calibrator_policy_test PRIVATE cxx_std_14)
    target_link_libraries(joint_pose_calibrator_policy_test
      space_assembly_runtime_joint_pose_calibration
      ${catkin_LIBRARIES}
    )
  endif()
endif()

install(TARGETS ${runtime_targets}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)
