cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_planner)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  controller_manager_msgs
  franka_msgs
  geometry_msgs
  roscpp
  space_assembly_common
  space_assembly_msgs
)

find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS
    controller_manager_msgs
    franka_msgs
    geometry_msgs
    roscpp
    space_assembly_common
    space_assembly_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
  src/cartesian_trajectory_builder.cpp
  src/decoupled_trajectory.cpp
)

add_executable(planner
  src/planner.cpp
)

add_executable(trajectory_runtime
  src/trajectory_runtime.cpp
)

add_executable(trajectory_tracking_recorder
  src/trajectory_tracking_recorder.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_features(planner PRIVATE cxx_std_17)
target_compile_features(trajectory_runtime PRIVATE cxx_std_17)
target_compile_features(trajectory_tracking_recorder PRIVATE cxx_std_17)

add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})
add_dependencies(planner ${catkin_EXPORTED_TARGETS})
add_dependencies(trajectory_runtime ${catkin_EXPORTED_TARGETS})
add_dependencies(trajectory_tracking_recorder ${catkin_EXPORTED_TARGETS})

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
  yaml-cpp
)

target_link_libraries(planner
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
  yaml-cpp
)

target_link_libraries(trajectory_runtime
  ${catkin_LIBRARIES}
  yaml-cpp
)

target_link_libraries(trajectory_tracking_recorder
  ${catkin_LIBRARIES}
)

install(TARGETS ${PROJECT_NAME} planner trajectory_runtime trajectory_tracking_recorder
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)
