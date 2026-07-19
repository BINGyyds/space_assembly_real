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
  src/algorithms/admittance_algorithm.cpp
  src/algorithms/classical_impedance_algorithm.cpp
  src/algorithms/se3_impedance_algorithm.cpp
  src/configuration/admittance_controller_configuration.cpp
  src/configuration/impedance_controller_configuration.cpp
  src/controllers/admittance_controller.cpp
  src/controllers/admittance_trajectory_runtime.cpp
  src/controllers/impedance_controller.cpp
  src/controllers/impedance_controller_runtime.cpp
  src/franka/franka_model.cpp
  src/safety/hardware_safety.cpp
  src/safety/joint_reference_limiter.cpp
  src/safety/torque_controller_core.cpp
  src/trajectory/trajectory_command.cpp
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
