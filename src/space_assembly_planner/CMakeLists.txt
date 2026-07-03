cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_planner)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  franka_msgs
  geometry_msgs
  roscpp
  space_assembly_common
  space_assembly_msgs
)

find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS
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
  src/se3_quintic_trajectory.cpp
)

add_executable(se3_trajectory_reference_publisher
  src/se3_trajectory_reference_publisher.cpp
)

add_executable(se3_planner
  src/se3_planner.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_features(se3_trajectory_reference_publisher PRIVATE cxx_std_17)
target_compile_features(se3_planner PRIVATE cxx_std_17)

add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})
add_dependencies(se3_trajectory_reference_publisher ${catkin_EXPORTED_TARGETS})
add_dependencies(se3_planner ${catkin_EXPORTED_TARGETS})

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

target_link_libraries(se3_trajectory_reference_publisher
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

target_link_libraries(se3_planner
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

install(TARGETS ${PROJECT_NAME} se3_trajectory_reference_publisher se3_planner
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)
