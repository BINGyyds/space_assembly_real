cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_sensor)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  franka_msgs
  geometry_msgs
  roscpp
  space_assembly_common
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
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
  src/ft_sensor_calibration.cpp
)

target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)

add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

add_executable(ft_sensor_calibrator
  src/ft_sensor_calibrator.cpp
)

target_compile_features(ft_sensor_calibrator PRIVATE cxx_std_17)

add_dependencies(ft_sensor_calibrator ${catkin_EXPORTED_TARGETS})

target_link_libraries(ft_sensor_calibrator
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

add_executable(ft_sensor_compensator
  src/ft_sensor_compensator.cpp
)

target_compile_features(ft_sensor_compensator PRIVATE cxx_std_17)

add_dependencies(ft_sensor_compensator ${catkin_EXPORTED_TARGETS})

target_link_libraries(ft_sensor_compensator
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

install(TARGETS ${PROJECT_NAME} ft_sensor_calibrator ft_sensor_compensator
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)
