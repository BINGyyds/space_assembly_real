cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_apps)

find_package(catkin REQUIRED COMPONENTS
  franka_msgs
  geometry_msgs
  roscpp
  space_assembly_msgs
)

find_package(Eigen3 REQUIRED)

catkin_package(
  CATKIN_DEPENDS
    franka_msgs
    geometry_msgs
    roscpp
    space_assembly_msgs
)

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(basic_test
  src/basic_test.cpp
)

target_compile_features(basic_test PRIVATE cxx_std_17)

add_dependencies(basic_test ${catkin_EXPORTED_TARGETS})

target_link_libraries(basic_test
  ${catkin_LIBRARIES}
)

install(TARGETS basic_test
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
