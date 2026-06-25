cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_apps)

find_package(catkin REQUIRED COMPONENTS
  franka_msgs
  geometry_msgs
  roscpp
  space_assembly_common
  space_assembly_msgs
)

find_package(Eigen3 REQUIRED)

catkin_package(
  CATKIN_DEPENDS
    franka_msgs
    geometry_msgs
    roscpp
    space_assembly_common
    space_assembly_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(se3_cartesian_impedance_control
  src/se3_cartesian_impedance_control.cpp
)

target_compile_features(se3_cartesian_impedance_control PRIVATE cxx_std_17)

add_dependencies(se3_cartesian_impedance_control ${catkin_EXPORTED_TARGETS})

target_link_libraries(se3_cartesian_impedance_control
  ${catkin_LIBRARIES}
)

install(TARGETS se3_cartesian_impedance_control
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
