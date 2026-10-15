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
find_package(ZLIB REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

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
  ${JSONCPP_INCLUDE_DIRS}
)

# Offline contact-field model, PCF/CMR registration and the RAC capture law.
add_library(${PROJECT_NAME}
  src/npz_reader.cpp
  src/contact_field_model.cpp
  src/contact_field_registration.cpp
  src/symmetric_cmr.cpp
  src/capture.cpp
)
target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES} ZLIB::ZLIB ${JSONCPP_LIBRARIES})

add_executable(contact_manifold_task src/nodes/contact_manifold_task.cpp)
add_executable(contact_field_replay src/tools/contact_field_replay.cpp)

foreach(target ${PROJECT_NAME} contact_manifold_task contact_field_replay)
  target_compile_features(${target} PRIVATE cxx_std_17)
  add_dependencies(${target} ${catkin_EXPORTED_TARGETS})
endforeach()
target_link_libraries(contact_manifold_task ${PROJECT_NAME} ${catkin_LIBRARIES} ${JSONCPP_LIBRARIES})
target_link_libraries(contact_field_replay ${PROJECT_NAME} ${JSONCPP_LIBRARIES})

install(TARGETS ${PROJECT_NAME} contact_manifold_task contact_field_replay
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)
install(DIRECTORY lib/contact_field_models/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/lib/contact_field_models
)
