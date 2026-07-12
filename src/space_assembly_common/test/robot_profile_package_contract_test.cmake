cmake_minimum_required(VERSION 3.10)

if(NOT DEFINED SOURCE_ROOT)
  get_filename_component(TEST_DIRECTORY "${CMAKE_CURRENT_LIST_FILE}" DIRECTORY)
  get_filename_component(SOURCE_ROOT "${TEST_DIRECTORY}" DIRECTORY)
endif()
get_filename_component(SOURCE_ROOT "${SOURCE_ROOT}" ABSOLUTE)

file(READ "${SOURCE_ROOT}/CMakeLists.txt" COMMON_CMAKE)
file(READ "${SOURCE_ROOT}/package.xml" COMMON_PACKAGE)

set(VIOLATIONS "")

set(INTERFACE_HEADER
  "${SOURCE_ROOT}/include/space_assembly_common/interface_names.h")
set(INTERFACE_SOURCE "${SOURCE_ROOT}/src/interface_names.cpp")
set(INTERFACE_TEST "${SOURCE_ROOT}/test/interface_names_test.cpp")

foreach(REQUIRED_FILE IN ITEMS
    "${INTERFACE_HEADER}" "${INTERFACE_SOURCE}" "${INTERFACE_TEST}")
  if(NOT EXISTS "${REQUIRED_FILE}")
    list(APPEND VIOLATIONS "missing interface-name file: ${REQUIRED_FILE}")
  endif()
endforeach()

if(EXISTS "${INTERFACE_HEADER}")
  file(READ "${INTERFACE_HEADER}" INTERFACE_HEADER_CONTENT)
else()
  set(INTERFACE_HEADER_CONTENT "")
endif()
if(EXISTS "${INTERFACE_SOURCE}")
  file(READ "${INTERFACE_SOURCE}" INTERFACE_SOURCE_CONTENT)
else()
  set(INTERFACE_SOURCE_CONTENT "")
endif()

foreach(REQUIRED_TOKEN IN ITEMS
    InterfaceNames
    trajectory
    controller_status
    controller_cancel
    controller_diagnostics
    planner_command
    planner_status
    raw_wrench
    contact_wrench
    contact_state
    trajectory_error
    hardware_safety_status
    makeInterfaceNames)
  if(NOT INTERFACE_HEADER_CONTENT MATCHES "${REQUIRED_TOKEN}")
    list(APPEND VIOLATIONS
      "interface-name header missing token ${REQUIRED_TOKEN}")
  endif()
endforeach()
if(NOT INTERFACE_SOURCE_CONTENT MATCHES
   "validateAbsoluteRobotConfigNamespace")
  list(APPEND VIOLATIONS
    "interface-name resolver must reuse absolute namespace validation")
endif()
if(NOT COMMON_CMAKE MATCHES "src/interface_names[.]cpp")
  list(APPEND VIOLATIONS "common library missing interface_names.cpp")
endif()
if(NOT COMMON_CMAKE MATCHES "test/interface_names_test[.]cpp")
  list(APPEND VIOLATIONS "common tests missing interface_names_test.cpp")
endif()

if(NOT COMMON_CMAKE MATCHES "DEPENDS[ \t\r\n]+Eigen3")
  list(APPEND VIOLATIONS "catkin_package must export Eigen3")
endif()
if(NOT COMMON_PACKAGE MATCHES "<build_depend>eigen</build_depend>")
  list(APPEND VIOLATIONS "package.xml must build-depend on eigen")
endif()
if(NOT COMMON_PACKAGE MATCHES
   "<build_export_depend>eigen</build_export_depend>")
  list(APPEND VIOLATIONS "package.xml must build-export-depend on eigen")
endif()

if(VIOLATIONS)
  list(JOIN VIOLATIONS "\n  - " VIOLATION_TEXT)
  message(FATAL_ERROR
    "Common robot-profile package contract violations:\n  - ${VIOLATION_TEXT}"
  )
endif()

message(STATUS "Common robot-profile package contract passed")
