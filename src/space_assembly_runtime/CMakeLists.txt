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
    space_assembly_runtime_startup_config
    space_assembly_runtime_policies
    space_assembly_runtime_trajectory
    space_assembly_runtime_recording
    space_assembly_runtime_benchmark
  CATKIN_DEPENDS
    controller_manager_msgs
    franka_msgs
    geometry_msgs
    roscpp
    sensor_msgs
    space_assembly_common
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
  src/trajectory.cpp
)

add_library(space_assembly_runtime_startup_config
  src/startup_config.cpp
)

add_library(space_assembly_runtime_policies
  src/policies.cpp
)

add_library(space_assembly_runtime_recording
  src/recording.cpp
)

add_library(space_assembly_runtime_benchmark
  src/benchmark.cpp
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
add_executable(ft_sensor_joint_pose_calibrator src/tools/ft_joint_calibrator.cpp)
add_executable(capture_benchmark_target
  src/tools/capture_benchmark_target.cpp
)
add_executable(benchmark_runner src/nodes/benchmark_runner.cpp)

set(runtime_targets
  space_assembly_runtime_startup_config
  space_assembly_runtime_policies
  space_assembly_runtime_trajectory
  space_assembly_runtime_recording
  space_assembly_runtime_benchmark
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
  capture_benchmark_target
  benchmark_runner
)
foreach(target IN LISTS runtime_targets)
  if("${target}" STREQUAL "space_assembly_runtime_policies" OR
     "${target}" STREQUAL "controller_watchdog")
    target_compile_features(${target} PRIVATE cxx_std_14)
  else()
    target_compile_features(${target} PRIVATE cxx_std_17)
  endif()
  add_dependencies(${target} ${catkin_EXPORTED_TARGETS})
endforeach()

target_link_libraries(space_assembly_runtime_trajectory ${catkin_LIBRARIES} yaml-cpp)
target_link_libraries(space_assembly_runtime_startup_config ${catkin_LIBRARIES})
target_link_libraries(space_assembly_runtime_policies ${catkin_LIBRARIES})
target_link_libraries(space_assembly_runtime_recording ${catkin_LIBRARIES} yaml-cpp)
target_link_libraries(space_assembly_runtime_benchmark ${catkin_LIBRARIES})
target_link_libraries(cartesian_planner space_assembly_runtime_trajectory ${catkin_LIBRARIES} yaml-cpp)
target_link_libraries(planner_command_sender ${catkin_LIBRARIES} yaml-cpp)
target_link_libraries(contact_detector
  space_assembly_runtime_policies
  ${catkin_LIBRARIES}
)
target_link_libraries(controller_watchdog
  space_assembly_runtime_policies
  ${catkin_LIBRARIES}
)
target_link_libraries(robot_profile_static_tf_publisher ${catkin_LIBRARIES})
target_link_libraries(experiment_recorder
  space_assembly_runtime_recording
  ${catkin_LIBRARIES}
  yaml-cpp
)
target_link_libraries(trajectory_tracking_recorder space_assembly_runtime_recording ${catkin_LIBRARIES})
target_link_libraries(reset_home
  space_assembly_runtime_policies
  ${catkin_LIBRARIES}
  Franka::Franka
)
target_link_libraries(set_franka_load
  space_assembly_runtime_startup_config
  ${catkin_LIBRARIES}
)
target_link_libraries(ft_sensor_joint_pose_calibrator
  space_assembly_runtime_policies
  space_assembly_runtime_recording
  ${catkin_LIBRARIES}
  Franka::Franka
)
target_link_libraries(capture_benchmark_target
  space_assembly_runtime_benchmark
  ${catkin_LIBRARIES}
)
target_link_libraries(benchmark_runner
  space_assembly_runtime_benchmark
  ${catkin_LIBRARIES}
)
if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)

  add_rostest_gtest(space_assembly_runtime_benchmark_runner_rostest
    test/benchmark_runner.test
    test/benchmark_runner_rostest.cpp
  )
  if(TARGET space_assembly_runtime_benchmark_runner_rostest)
    target_compile_features(space_assembly_runtime_benchmark_runner_rostest
      PRIVATE cxx_std_17
    )
    add_dependencies(space_assembly_runtime_benchmark_runner_rostest
      ${catkin_EXPORTED_TARGETS}
    )
    target_link_libraries(space_assembly_runtime_benchmark_runner_rostest
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(space_assembly_runtime_benchmark_test
    test/benchmark_test.cpp
  )
  if(TARGET space_assembly_runtime_benchmark_test)
    target_compile_features(space_assembly_runtime_benchmark_test
      PRIVATE cxx_std_17
    )
    target_link_libraries(space_assembly_runtime_benchmark_test
      space_assembly_runtime_benchmark
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(space_assembly_runtime_trajectory_test
    test/trajectory_test.cpp
  )
  if(TARGET space_assembly_runtime_trajectory_test)
    target_compile_features(space_assembly_runtime_trajectory_test
      PRIVATE cxx_std_17
    )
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
    target_compile_features(space_assembly_runtime_recording_test
      PRIVATE cxx_std_17
    )
    add_dependencies(space_assembly_runtime_recording_test
      ${catkin_EXPORTED_TARGETS}
    )
    target_link_libraries(space_assembly_runtime_recording_test
      space_assembly_runtime_recording
      ${catkin_LIBRARIES}
      yaml-cpp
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
