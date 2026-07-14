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
  src/controller.cpp
  src/controller_configuration.cpp
  src/controller_runtime.cpp
  src/controller_safety.cpp
  src/franka_model.cpp
  src/hardware_safety.cpp
  src/impedance_controller.cpp
  src/se3_impedance_algorithm.cpp
  src/trajectory_command.cpp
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
  catkin_add_gtest(control_algorithm_test
    test/control_algorithm_test.cpp
  )
  if(TARGET control_algorithm_test)
    target_compile_features(control_algorithm_test PRIVATE cxx_std_17)
    target_compile_definitions(control_algorithm_test
      PRIVATE EIGEN_RUNTIME_NO_MALLOC
    )
    target_link_libraries(control_algorithm_test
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
