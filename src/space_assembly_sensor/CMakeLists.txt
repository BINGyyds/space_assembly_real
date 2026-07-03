cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_sensor)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  franka_msgs
  geometry_msgs
  roscpp
  space_assembly_common
  space_assembly_model
  trajectory_msgs
)

find_package(Eigen3 REQUIRED)

set(KW_SDK_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/include)
set(KW_SDK_LIB_DIR ${CMAKE_CURRENT_SOURCE_DIR}/lib)
set(KW_SDK_LIBRARY ${KW_SDK_LIB_DIR}/libkw-c-lib.so)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS
    franka_msgs
    geometry_msgs
    roscpp
    space_assembly_common
    space_assembly_model
    trajectory_msgs
)

include_directories(
  include
  ${KW_SDK_INCLUDE_DIR}
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(kw_sdk SHARED IMPORTED)
set_target_properties(kw_sdk PROPERTIES
  IMPORTED_LOCATION ${KW_SDK_LIBRARY}
  INTERFACE_INCLUDE_DIRECTORIES ${KW_SDK_INCLUDE_DIR}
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

add_executable(ft_sensor_auto_sampler
  src/ft_sensor_auto_sampler.cpp
)

target_compile_features(ft_sensor_auto_sampler PRIVATE cxx_std_17)

add_dependencies(ft_sensor_auto_sampler ${catkin_EXPORTED_TARGETS})

target_link_libraries(ft_sensor_auto_sampler
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

add_executable(ft_sensor_auto_sampling_ik_check
  src/ft_sensor_auto_sampling_ik_check.cpp
)

target_compile_features(ft_sensor_auto_sampling_ik_check PRIVATE cxx_std_17)

add_dependencies(ft_sensor_auto_sampling_ik_check ${catkin_EXPORTED_TARGETS})

target_link_libraries(ft_sensor_auto_sampling_ik_check
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

add_executable(ft_sensor_contact_wrench_publisher
  src/ft_sensor_contact_wrench_publisher.cpp
)

target_compile_features(ft_sensor_contact_wrench_publisher PRIVATE cxx_std_17)

add_dependencies(ft_sensor_contact_wrench_publisher ${catkin_EXPORTED_TARGETS})

target_link_libraries(ft_sensor_contact_wrench_publisher
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

add_executable(ft_sensor_raw_publisher
  src/ft_sensor_raw_publisher.cpp
)

target_compile_features(ft_sensor_raw_publisher PRIVATE cxx_std_17)

add_dependencies(ft_sensor_raw_publisher ${catkin_EXPORTED_TARGETS})

target_link_libraries(ft_sensor_raw_publisher
  kw_sdk
  ${catkin_LIBRARIES}
  pthread
)

set_target_properties(ft_sensor_raw_publisher PROPERTIES
  BUILD_RPATH ${KW_SDK_LIB_DIR}
  INSTALL_RPATH ${KW_SDK_LIB_DIR}
)

install(TARGETS
    ${PROJECT_NAME}
    ft_sensor_calibrator
    ft_sensor_auto_sampler
    ft_sensor_auto_sampling_ik_check
    ft_sensor_contact_wrench_publisher
    ft_sensor_raw_publisher
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(FILES ${KW_SDK_LIBRARY}
  DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)
