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
)

add_library(${PROJECT_NAME}
  src/contact_manifold.cpp
  src/registration.cpp
  src/wrench_reference.cpp
  src/research_anchored_step.cpp
  src/capture_anchor_binding.cpp
)
add_executable(contact_manifold_task src/nodes/contact_manifold_task.cpp)
add_executable(registration_offline_smoke
  src/tools/registration_offline_smoke.cpp
)

foreach(target ${PROJECT_NAME} contact_manifold_task registration_offline_smoke)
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

catkin_install_python(PROGRAMS scripts/contact_field_worker.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Frozen pose-only numerical runtime, installed with the estimator.
install(DIRECTORY lib/contact_field_runtime/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/lib/contact_field_runtime
  PATTERN "__pycache__" EXCLUDE
)

install(DIRECTORY lib/precomputed_capture/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/lib/precomputed_capture
)

if(CATKIN_ENABLE_TESTING)
  add_executable(test_precomputed_capture tests/test_precomputed_capture.cpp)
  target_compile_features(test_precomputed_capture PRIVATE cxx_std_17)
  target_link_libraries(test_precomputed_capture ${PROJECT_NAME} ${catkin_LIBRARIES})
  add_test(NAME precomputed_capture COMMAND $<TARGET_FILE:test_precomputed_capture>
    ${CMAKE_CURRENT_SOURCE_DIR}/lib/precomputed_capture/inputs.json)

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
endif()
