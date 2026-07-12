cmake_minimum_required(VERSION 3.10)

if(NOT DEFINED SOURCE_ROOT)
  get_filename_component(TEST_DIRECTORY "${CMAKE_CURRENT_LIST_FILE}" DIRECTORY)
  get_filename_component(SOURCE_ROOT "${TEST_DIRECTORY}" DIRECTORY)
endif()
get_filename_component(SOURCE_ROOT "${SOURCE_ROOT}" ABSOLUTE)

set(VIOLATIONS "")
set(MESSAGE_PATH "${SOURCE_ROOT}/msg/FtWrenchStamped.msg")
set(CONTACT_STATE_PATH "${SOURCE_ROOT}/msg/ContactState.msg")

if(EXISTS "${MESSAGE_PATH}")
  file(READ "${MESSAGE_PATH}" MESSAGE_SCHEMA)
else()
  set(MESSAGE_SCHEMA "")
  list(APPEND VIOLATIONS "missing FT wrench message: ${MESSAGE_PATH}")
endif()

foreach(REQUIRED_FIELD
    "std_msgs/Header[ \t]+header"
    "uint64[ \t]+source_frame_number"
    "geometry_msgs/Wrench[ \t]+wrench")
  if(NOT "${MESSAGE_SCHEMA}" MATCHES "${REQUIRED_FIELD}")
    list(APPEND VIOLATIONS "missing FT wrench field ${REQUIRED_FIELD}")
  endif()
endforeach()

if(EXISTS "${CONTACT_STATE_PATH}")
  file(READ "${CONTACT_STATE_PATH}" CONTACT_STATE_SCHEMA)
else()
  set(CONTACT_STATE_SCHEMA "")
  list(APPEND VIOLATIONS "missing contact state message: ${CONTACT_STATE_PATH}")
endif()
foreach(REQUIRED_CONTACT_FIELD
    "std_msgs/Header[ \t]+header"
    "uint64[ \t]+source_frame_number"
    "bool[ \t]+valid")
  if(NOT "${CONTACT_STATE_SCHEMA}" MATCHES "${REQUIRED_CONTACT_FIELD}")
    list(APPEND VIOLATIONS
      "missing ContactState field ${REQUIRED_CONTACT_FIELD}")
  endif()
endforeach()

file(READ "${SOURCE_ROOT}/CMakeLists.txt" MESSAGE_CMAKE)
if(NOT "${MESSAGE_CMAKE}" MATCHES "FtWrenchStamped[.]msg")
  list(APPEND VIOLATIONS "FtWrenchStamped.msg is not registered for generation")
endif()

file(READ "${SOURCE_ROOT}/package.xml" MESSAGE_PACKAGE)
foreach(EXPORTED_MESSAGE_DEPENDENCY geometry_msgs std_msgs)
  if(NOT "${MESSAGE_PACKAGE}" MATCHES
      "<depend>${EXPORTED_MESSAGE_DEPENDENCY}</depend>")
    list(APPEND VIOLATIONS
      "missing exported ${EXPORTED_MESSAGE_DEPENDENCY} package dependency")
  endif()
endforeach()
if("${MESSAGE_CMAKE};${MESSAGE_PACKAGE}" MATCHES "sensor_msgs")
  list(APPEND VIOLATIONS "unused sensor_msgs dependency remains")
endif()

list(LENGTH VIOLATIONS VIOLATION_COUNT)
if(VIOLATION_COUNT GREATER 0)
  string(REPLACE ";" "\n  - " VIOLATION_TEXT "${VIOLATIONS}")
  message(FATAL_ERROR "FT wrench message contract violations:\n  - ${VIOLATION_TEXT}")
endif()

message(STATUS "FT wrench message contract passed")
