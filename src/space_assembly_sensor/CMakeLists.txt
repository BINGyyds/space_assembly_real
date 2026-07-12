cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_sensor)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  franka_msgs
  geometry_msgs
  roscpp
  space_assembly_common
  space_assembly_msgs
  xmlrpcpp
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
    space_assembly_msgs
    xmlrpcpp
  DEPENDS Eigen3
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
  src/ft_sensor_profile.cpp
  src/ft_sample_pairer.cpp
  src/ft_wrench_filter.cpp
)

target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)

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
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
  pthread
)

set_target_properties(ft_sensor_raw_publisher PROPERTIES
  BUILD_RPATH ${KW_SDK_LIB_DIR}
  INSTALL_RPATH ${KW_SDK_LIB_DIR}
)

if(CATKIN_ENABLE_TESTING)
  add_test(NAME space_assembly_sensor_robot_profile_consumer_contract_test
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/robot_profile_consumer_contract_test.cmake
  )

  catkin_add_gtest(ft_sensor_calibration_test
    test/ft_sensor_calibration_test.cpp
  )
  if(TARGET ft_sensor_calibration_test)
    target_compile_features(ft_sensor_calibration_test PRIVATE cxx_std_17)
    target_link_libraries(ft_sensor_calibration_test
      ${PROJECT_NAME}
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(ft_sensor_profile_test
    test/ft_sensor_profile_test.cpp
  )
  if(TARGET ft_sensor_profile_test)
    target_compile_features(ft_sensor_profile_test PRIVATE cxx_std_17)
    target_link_libraries(ft_sensor_profile_test
      ${PROJECT_NAME}
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(ft_sample_pairer_test
    test/ft_sample_pairer_test.cpp
  )
  if(TARGET ft_sample_pairer_test)
    target_compile_features(ft_sample_pairer_test PRIVATE cxx_std_17)
    add_dependencies(ft_sample_pairer_test ${catkin_EXPORTED_TARGETS})
    target_link_libraries(ft_sample_pairer_test
      ${PROJECT_NAME}
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(ft_wrench_filter_test
    test/ft_wrench_filter_test.cpp
  )
  if(TARGET ft_wrench_filter_test)
    target_compile_features(ft_wrench_filter_test PRIVATE cxx_std_17)
    add_dependencies(ft_wrench_filter_test ${catkin_EXPORTED_TARGETS})
    target_link_libraries(ft_wrench_filter_test
      ${PROJECT_NAME}
      ${catkin_LIBRARIES}
    )
  endif()
endif()

install(TARGETS
    ${PROJECT_NAME}
    ft_sensor_calibrator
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
