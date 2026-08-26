cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_estimation)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  franka_msgs
  geometry_msgs
  roscpp
  space_assembly_common
  space_assembly_msgs
  space_assembly_runtime
  std_msgs
)
find_package(Eigen3 REQUIRED)
set(Eigen3_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIRS})

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS
    franka_msgs
    geometry_msgs
    roscpp
    space_assembly_common
    space_assembly_msgs
    space_assembly_runtime
    std_msgs
  DEPENDS Eigen3
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(${PROJECT_NAME}
  src/contact_manifold.cpp
  src/registration.cpp
  src/wrench_reference.cpp
)
add_executable(contact_manifold_task src/nodes/contact_manifold_task.cpp)
add_executable(registration_offline_smoke
  src/tools/registration_offline_smoke.cpp
)

foreach(target ${PROJECT_NAME} contact_manifold_task registration_offline_smoke)
  target_compile_features(${target} PRIVATE cxx_std_17)
  add_dependencies(${target} ${catkin_EXPORTED_TARGETS})
endforeach()

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
)
target_link_libraries(contact_manifold_task
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)
target_link_libraries(registration_offline_smoke
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

install(TARGETS ${PROJECT_NAME} contact_manifold_task registration_offline_smoke
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)
