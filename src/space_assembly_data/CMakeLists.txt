cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_data)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  franka_msgs
  geometry_msgs
  roscpp
  sensor_msgs
  space_assembly_common
  space_assembly_msgs
  std_msgs
)

find_package(Eigen3 REQUIRED)

catkin_package(
  CATKIN_DEPENDS
    franka_msgs
    geometry_msgs
    roscpp
    sensor_msgs
    space_assembly_common
    space_assembly_msgs
    std_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(contact_detector
  src/contact_detector.cpp
)

add_executable(experiment_recorder
  src/experiment_recorder.cpp
)

add_executable(trajectory_tracking_recorder
  src/trajectory_tracking_recorder.cpp
)

target_compile_features(contact_detector PRIVATE cxx_std_17)
target_compile_features(experiment_recorder PRIVATE cxx_std_17)
target_compile_features(trajectory_tracking_recorder PRIVATE cxx_std_17)

add_dependencies(contact_detector ${catkin_EXPORTED_TARGETS})
add_dependencies(experiment_recorder ${catkin_EXPORTED_TARGETS})
add_dependencies(trajectory_tracking_recorder ${catkin_EXPORTED_TARGETS})

target_link_libraries(contact_detector
  ${catkin_LIBRARIES}
)

target_link_libraries(experiment_recorder
  ${catkin_LIBRARIES}
)

target_link_libraries(trajectory_tracking_recorder
  ${catkin_LIBRARIES}
)

install(TARGETS contact_detector experiment_recorder trajectory_tracking_recorder
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
