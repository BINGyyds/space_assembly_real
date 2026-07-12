cmake_minimum_required(VERSION 3.10)

if(NOT DEFINED SOURCE_ROOT)
  get_filename_component(TEST_DIRECTORY "${CMAKE_CURRENT_LIST_FILE}" DIRECTORY)
  get_filename_component(SOURCE_ROOT "${TEST_DIRECTORY}" DIRECTORY)
endif()
get_filename_component(SOURCE_ROOT "${SOURCE_ROOT}" ABSOLUTE)

file(READ "${SOURCE_ROOT}/CMakeLists.txt" COMMON_CMAKE)
file(READ "${SOURCE_ROOT}/package.xml" COMMON_PACKAGE)

set(VIOLATIONS "")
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
