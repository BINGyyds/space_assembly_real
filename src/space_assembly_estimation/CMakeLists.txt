cmake_minimum_required(VERSION 3.0.2)
project(space_assembly_estimation)

add_compile_options(-Wall -Wextra -Wpedantic)

find_package(catkin REQUIRED COMPONENTS
  franka_msgs
  geometry_msgs
  message_generation
  rospy
  roscpp
  space_assembly_common
  space_assembly_msgs
  space_assembly_runtime
  std_msgs
)
find_package(Eigen3 REQUIRED)
set(Eigen3_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIRS})
find_package(ZLIB REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(JSONCPP REQUIRED jsoncpp)

add_service_files(FILES RegisterContactField.srv EvaluateCaptureAnchor.srv)
generate_messages(DEPENDENCIES std_msgs)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS
    franka_msgs
    geometry_msgs
    message_runtime
    rospy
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

# Frozen PCF/CMR backend: NumPy model files, K60 field, registration and
# information. No ROS dependency, so the offline replay can run it directly.
add_library(space_assembly_contact_field
  src/npz_reader.cpp
  src/contact_field_model.cpp
  src/contact_field_registration.cpp
  src/symmetric_cmr.cpp
)
target_compile_features(space_assembly_contact_field PRIVATE cxx_std_17)
target_link_libraries(space_assembly_contact_field
  ${catkin_LIBRARIES}
  ZLIB::ZLIB
  OpenSSL::Crypto
  ${JSONCPP_LIBRARIES}
)
add_executable(contact_field_replay src/tools/contact_field_replay.cpp)
target_compile_features(contact_field_replay PRIVATE cxx_std_17)
target_link_libraries(contact_field_replay space_assembly_contact_field ${JSONCPP_LIBRARIES})

# Service boundary of the frozen backend (request checks, cache, shared probes).
add_library(space_assembly_contact_field_worker src/contact_field_worker.cpp)
target_compile_features(space_assembly_contact_field_worker PRIVATE cxx_std_17)
add_dependencies(space_assembly_contact_field_worker ${${PROJECT_NAME}_EXPORTED_TARGETS})
target_link_libraries(space_assembly_contact_field_worker space_assembly_contact_field)
add_executable(contact_field_node src/nodes/contact_field_node.cpp)
target_compile_features(contact_field_node PRIVATE cxx_std_17)
add_dependencies(contact_field_node ${${PROJECT_NAME}_EXPORTED_TARGETS})
target_link_libraries(contact_field_node space_assembly_contact_field_worker ${catkin_LIBRARIES})

add_library(${PROJECT_NAME}
  src/contact_manifold.cpp
  src/registration.cpp
  src/wrench_reference.cpp
  src/research_anchored_step.cpp
  src/capture_anchor_binding.cpp
)
add_executable(contact_manifold_task src/nodes/contact_manifold_task.cpp)

foreach(target ${PROJECT_NAME} contact_manifold_task)
  target_compile_features(${target} PRIVATE cxx_std_17)
  add_dependencies(${target} ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
endforeach()

target_link_libraries(${PROJECT_NAME}
  ${catkin_LIBRARIES}
)
target_link_libraries(contact_manifold_task
  ${PROJECT_NAME}
  ${catkin_LIBRARIES}
)

install(TARGETS ${PROJECT_NAME} contact_manifold_task space_assembly_contact_field
  space_assembly_contact_field_worker contact_field_node contact_field_replay
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)

catkin_install_python(PROGRAMS scripts/contact_field_worker.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Frozen pose-only numerical runtime, installed with the estimator.
install(DIRECTORY lib/contact_field_runtime/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/lib/contact_field_runtime
  PATTERN "__pycache__" EXCLUDE
)

if(CATKIN_ENABLE_TESTING)
  add_executable(test_registration_correction tests/test_registration_correction.cpp)
  target_compile_features(test_registration_correction PRIVATE cxx_std_17)
  target_link_libraries(test_registration_correction ${PROJECT_NAME} ${catkin_LIBRARIES})
  add_test(NAME registration_correction COMMAND $<TARGET_FILE:test_registration_correction>)
  add_executable(test_capture_protocol tests/test_capture_protocol.cpp)
  target_compile_features(test_capture_protocol PRIVATE cxx_std_17)
  add_test(NAME capture_protocol COMMAND $<TARGET_FILE:test_capture_protocol>)
  add_executable(test_moving_anchor tests/test_moving_anchor.cpp)
  target_compile_features(test_moving_anchor PRIVATE cxx_std_17)
  target_link_libraries(test_moving_anchor ${PROJECT_NAME} ${catkin_LIBRARIES})
  add_test(NAME moving_anchor COMMAND $<TARGET_FILE:test_moving_anchor>)
  add_executable(test_contact_field_worker tests/test_contact_field_worker.cpp)
  target_compile_features(test_contact_field_worker PRIVATE cxx_std_17)
  add_dependencies(test_contact_field_worker ${${PROJECT_NAME}_EXPORTED_TARGETS})
  target_link_libraries(test_contact_field_worker space_assembly_contact_field_worker)
  add_test(NAME contact_field_worker COMMAND $<TARGET_FILE:test_contact_field_worker>
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/contact_field_runtime ${CMAKE_CURRENT_SOURCE_DIR}/lib/offline_data.csv)
endif()
