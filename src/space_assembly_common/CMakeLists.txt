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
  src/geometry.cpp
  src/robot_config.cpp
  src/ros_utils.cpp
  src/trajectory.cpp
)

target_compile_features(${PROJECT_NAME} PRIVATE cxx_std_17)

add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(${PROJECT_NAME}_ros_utils_test
    test/ros_utils_test.cpp
  )
  if(TARGET ${PROJECT_NAME}_ros_utils_test)
    target_compile_features(${PROJECT_NAME}_ros_utils_test PRIVATE cxx_std_17)
    target_link_libraries(${PROJECT_NAME}_ros_utils_test
      ${PROJECT_NAME}
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(${PROJECT_NAME}_geometry_test
    test/geometry_test.cpp
  )
  if(TARGET ${PROJECT_NAME}_geometry_test)
    target_compile_features(${PROJECT_NAME}_geometry_test PRIVATE cxx_std_17)
    target_link_libraries(${PROJECT_NAME}_geometry_test
      ${PROJECT_NAME}
      ${catkin_LIBRARIES}
    )
  endif()

  catkin_add_gtest(${PROJECT_NAME}_reference_trajectory_sampler_test
    test/reference_trajectory_sampler_test.cpp
  )
  if(TARGET ${PROJECT_NAME}_reference_trajectory_sampler_test)
    target_compile_features(${PROJECT_NAME}_reference_trajectory_sampler_test
      PRIVATE cxx_std_17
    )
    target_link_libraries(${PROJECT_NAME}_reference_trajectory_sampler_test
      ${PROJECT_NAME}
      ${catkin_LIBRARIES}
    )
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
