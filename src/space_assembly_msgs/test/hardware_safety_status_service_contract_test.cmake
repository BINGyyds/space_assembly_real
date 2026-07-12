cmake_minimum_required(VERSION 3.10)

if(NOT DEFINED SOURCE_ROOT)
  get_filename_component(TEST_DIRECTORY "${CMAKE_CURRENT_LIST_FILE}" DIRECTORY)
  get_filename_component(SOURCE_ROOT "${TEST_DIRECTORY}" DIRECTORY)
endif()
get_filename_component(SOURCE_ROOT "${SOURCE_ROOT}" ABSOLUTE)

set(VIOLATIONS "")
set(SERVICE_PATH "${SOURCE_ROOT}/srv/HardwareSafetyStatus.srv")

if(EXISTS "${SERVICE_PATH}")
  file(READ "${SERVICE_PATH}" SERVICE_SCHEMA)
else()
  set(SERVICE_SCHEMA "")
  list(APPEND VIOLATIONS "missing hardware safety status service: ${SERVICE_PATH}")
endif()

# HardwareSafetyStatus is a read-only, live query. Its request is deliberately
# empty: callers must not pass a desired state or use a cached rosparam value as
# a substitute for the service response.
if(NOT "${SERVICE_SCHEMA}" MATCHES
    "^[ \t\r\n]*(#[^\r\n]*[\r\n]+[ \t\r\n]*)*---[ \t\r\n]")
  list(APPEND VIOLATIONS
    "HardwareSafetyStatus request must be empty and separated by ---")
endif()

foreach(REQUIRED_RESPONSE_FIELD
    "bool[ \t]+ready"
    "string[ \t]+robot_profile_id"
    "string[ \t]+collision_profile_id"
    "int32[ \t]+collision_profile_version"
    "string[ \t]+detail")
  if(NOT "${SERVICE_SCHEMA}" MATCHES "${REQUIRED_RESPONSE_FIELD}")
    list(APPEND VIOLATIONS
      "missing HardwareSafetyStatus response field ${REQUIRED_RESPONSE_FIELD}")
  endif()
endforeach()

file(READ "${SOURCE_ROOT}/CMakeLists.txt" MESSAGE_CMAKE)
if(NOT "${MESSAGE_CMAKE}" MATCHES
    "add_service_files[ \t\r\n]*[(][^)]*HardwareSafetyStatus[.]srv")
  list(APPEND VIOLATIONS
    "HardwareSafetyStatus.srv is not registered with add_service_files")
endif()
if(NOT "${MESSAGE_CMAKE}" MATCHES "generate_messages[ \t\r\n]*[(]")
  list(APPEND VIOLATIONS "generate_messages wiring is missing")
endif()
if(NOT "${MESSAGE_CMAKE}" MATCHES
    "add_test[ \t\r\n]*[(][ \t\r\n]*NAME[ \t]+[$][{]PROJECT_NAME[}]_hardware_safety_status_service_contract_test")
  list(APPEND VIOLATIONS
    "hardware safety status service contract is not registered with CTest")
endif()

file(READ "${SOURCE_ROOT}/package.xml" MESSAGE_PACKAGE)
if(NOT "${MESSAGE_PACKAGE}" MATCHES
    "<build_depend>message_generation</build_depend>")
  list(APPEND VIOLATIONS "missing message_generation build dependency")
endif()
if(NOT "${MESSAGE_PACKAGE}" MATCHES
    "<exec_depend>message_runtime</exec_depend>")
  list(APPEND VIOLATIONS "missing message_runtime exec dependency")
endif()
if(NOT "${MESSAGE_CMAKE}" MATCHES
    "CATKIN_DEPENDS[^)]*message_runtime")
  list(APPEND VIOLATIONS
    "message_runtime is not exported through catkin_package")
endif()

list(LENGTH VIOLATIONS VIOLATION_COUNT)
if(VIOLATION_COUNT GREATER 0)
  string(REPLACE ";" "\n  - " VIOLATION_TEXT "${VIOLATIONS}")
  message(FATAL_ERROR
    "Hardware safety status service contract violations:\n  - ${VIOLATION_TEXT}")
endif()

message(STATUS "Hardware safety status service contract passed")
