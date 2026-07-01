cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_apps)

find_package(catkin REQUIRED COMPONENTS
  controller_manager_msgs
  franka_msgs
  geometry_msgs
  roscpp
  space_assembly_common
  space_assembly_msgs
)

find_package(Eigen3 REQUIRED)
find_package(Franka REQUIRED)

catkin_package(
  CATKIN_DEPENDS
    franka_msgs
    controller_manager_msgs
    geometry_msgs
    roscpp
    space_assembly_common
    space_assembly_msgs
  DEPENDS Franka
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(se3_cartesian_impedance_control
  src/se3_cartesian_impedance_control.cpp
)

add_executable(reset_home
  src/reset_home.cpp
)

add_executable(set_franka_load
  src/set_franka_load.cpp
)

target_compile_features(se3_cartesian_impedance_control PRIVATE cxx_std_17)
target_compile_features(reset_home PRIVATE cxx_std_17)
target_compile_features(set_franka_load PRIVATE cxx_std_17)

add_dependencies(se3_cartesian_impedance_control ${catkin_EXPORTED_TARGETS})
add_dependencies(reset_home ${catkin_EXPORTED_TARGETS})
add_dependencies(set_franka_load ${catkin_EXPORTED_TARGETS})

target_link_libraries(se3_cartesian_impedance_control
  ${catkin_LIBRARIES}
)

target_link_libraries(reset_home
  ${catkin_LIBRARIES}
  Franka::Franka
)

target_link_libraries(set_franka_load
  ${catkin_LIBRARIES}
)

install(TARGETS se3_cartesian_impedance_control reset_home set_franka_load
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
