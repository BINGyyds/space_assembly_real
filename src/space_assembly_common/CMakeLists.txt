cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_common)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  franka_msgs
  geometry_msgs
  roscpp
  space_assembly_msgs
  xmlrpcpp
)

find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS
    franka_msgs
    geometry_msgs
    roscpp
    space_assembly_msgs
    xmlrpcpp
  DEPENDS Eigen3
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
  src/config_resolution.cpp
  src/interface_names.cpp
  src/lie_group.cpp
  src/math_utils.cpp
  src/reference_trajectory_sampler.cpp
  src/robot_profile.cpp
  src/ros_params.cpp
  src/tcp_frame.cpp
  src/transformations.cpp
)

target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)

add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

if(CATKIN_ENABLE_TESTING)
  add_test(NAME ${PROJECT_NAME}_robot_profile_package_contract_test
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_ROOT=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/test/robot_profile_package_contract_test.cmake
  )

  catkin_add_gtest(${PROJECT_NAME}_config_resolution_test
    test/config_resolution_test.cpp
  )
  if(TARGET ${PROJECT_NAME}_config_resolution_test)
    target_compile_features(${PROJECT_NAME}_config_resolution_test
      PRIVATE cxx_std_17
    )
    target_link_libraries(${PROJECT_NAME}_config_resolution_test
      ${PROJECT_NAME}
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(${PROJECT_NAME}_robot_profile_test
    test/robot_profile_test.cpp
  )
  if(TARGET ${PROJECT_NAME}_robot_profile_test)
    target_compile_features(${PROJECT_NAME}_robot_profile_test PRIVATE cxx_std_17)
    target_link_libraries(${PROJECT_NAME}_robot_profile_test ${PROJECT_NAME} ${catkin_LIBRARIES})
  endif()

  catkin_add_gtest(${PROJECT_NAME}_interface_names_test
    test/interface_names_test.cpp
  )
  if(TARGET ${PROJECT_NAME}_interface_names_test)
    target_compile_features(${PROJECT_NAME}_interface_names_test PRIVATE cxx_std_17)
    target_link_libraries(${PROJECT_NAME}_interface_names_test
      ${PROJECT_NAME}
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(${PROJECT_NAME}_geometry_test
    test/geometry_test.cpp
  )
  if(TARGET ${PROJECT_NAME}_geometry_test)
    target_compile_features(${PROJECT_NAME}_geometry_test PRIVATE cxx_std_17)
    target_link_libraries(${PROJECT_NAME}_geometry_test ${PROJECT_NAME} ${catkin_LIBRARIES})
  endif()

  catkin_add_gtest(${PROJECT_NAME}_reference_trajectory_sampler_test
    test/reference_trajectory_sampler_test.cpp
  )
  if(TARGET ${PROJECT_NAME}_reference_trajectory_sampler_test)
    target_compile_features(${PROJECT_NAME}_reference_trajectory_sampler_test PRIVATE cxx_std_17)
    target_link_libraries(${PROJECT_NAME}_reference_trajectory_sampler_test ${PROJECT_NAME} ${catkin_LIBRARIES})
  endif()
endif()

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)
