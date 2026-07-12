cmake_minimum_required(VERSION 3.10)

if(NOT DEFINED SOURCE_ROOT)
  get_filename_component(TEST_DIRECTORY "${CMAKE_CURRENT_LIST_FILE}" DIRECTORY)
  get_filename_component(SOURCE_ROOT "${TEST_DIRECTORY}" DIRECTORY)
endif()
get_filename_component(SOURCE_ROOT "${SOURCE_ROOT}" ABSOLUTE)

set(VIOLATIONS "")

macro(read_contract_file VARIABLE PATH DETAIL)
  if(EXISTS "${PATH}")
    file(READ "${PATH}" ${VARIABLE})
  else()
    set(${VARIABLE} "")
    list(APPEND VIOLATIONS "missing ${DETAIL}: ${PATH}")
  endif()
endmacro()

macro(require_contract_match CONTENT PATTERN DETAIL)
  if(NOT "${CONTENT}" MATCHES "${PATTERN}")
    list(APPEND VIOLATIONS "missing ${DETAIL}")
  endif()
endmacro()

macro(forbid_contract_match CONTENT PATTERN DETAIL)
  if("${CONTENT}" MATCHES "${PATTERN}")
    list(APPEND VIOLATIONS "forbidden ${DETAIL}")
  endif()
endmacro()

macro(require_robot_profile_consumer SOURCE_VARIABLE CONSUMER_NAME)
  require_contract_match("${${SOURCE_VARIABLE}}"
    "space_assembly_common/robot_profile[.]h"
    "${CONSUMER_NAME} robot-profile include"
  )
  require_contract_match("${${SOURCE_VARIABLE}}"
    "getParam[ \\t\\r\\n]*[(][ \\t\\r\\n]*\"robot_config_ns\""
    "${CONSUMER_NAME} required robot_config_ns read"
  )
  require_contract_match("${${SOURCE_VARIABLE}}"
    "validateAbsoluteRobotConfigNamespace"
    "${CONSUMER_NAME} robot_config_ns validation"
  )
  require_contract_match("${${SOURCE_VARIABLE}}"
    "loadRobotKinematicsProfile"
    "${CONSUMER_NAME} typed robot-profile load"
  )

  string(REGEX MATCHALL "loadRobotKinematicsProfile[ \\t\\r\\n]*[(]"
    PROFILE_LOADS "${${SOURCE_VARIABLE}}")
  list(LENGTH PROFILE_LOADS PROFILE_LOAD_COUNT)
  if(NOT PROFILE_LOAD_COUNT EQUAL 1)
    list(APPEND VIOLATIONS
      "expected exactly one ${CONSUMER_NAME} robot-profile load, found ${PROFILE_LOAD_COUNT}"
    )
  endif()

  require_contract_match("${${SOURCE_VARIABLE}}"
    "tcp_config[ \\t\\r\\n]*=[ \\t\\r\\n]*robot_profile_?[.]tcp"
    "${CONSUMER_NAME} TCP config from typed robot profile"
  )
  require_contract_match("${${SOURCE_VARIABLE}}"
    "output_frame_id[ \\t\\r\\n]*=[ \\t\\r\\n]*robot_profile_?[.]tcp[.]frame_id"
    "${CONSUMER_NAME} output frame from typed robot profile"
  )

  forbid_contract_match("${${SOURCE_VARIABLE}}"
    "readTcpFrameParameters[ \\t\\r\\n]*[(]"
    "${CONSUMER_NAME} deprecated TCP reader"
  )
  forbid_contract_match("${${SOURCE_VARIABLE}}"
    "ros::NodeHandle[ \\t]+tcp_nh[ \\t]*[(][ \\t]*frames_nh"
    "${CONSUMER_NAME} legacy frames/tcp namespace"
  )
  forbid_contract_match("${${SOURCE_VARIABLE}}"
    "frames_nh[.]param[^;]*output_frame_id"
    "${CONSUMER_NAME} legacy frames/output_frame_id read"
  )
endmacro()

read_contract_file(CALIBRATOR_SOURCE
  "${SOURCE_ROOT}/src/ft_sensor_calibrator.cpp"
  "FT sensor calibrator source"
)
read_contract_file(CONTACT_PUBLISHER_SOURCE
  "${SOURCE_ROOT}/src/ft_sensor_contact_wrench_publisher.cpp"
  "FT sensor contact-wrench publisher source"
)

require_robot_profile_consumer(CALIBRATOR_SOURCE "ft_sensor_calibrator")
require_robot_profile_consumer(CONTACT_PUBLISHER_SOURCE
  "ft_sensor_contact_wrench_publisher")

# Task 2 intentionally leaves the sensor extrinsics, gravity, and calibration
# readers in their legacy namespaces. In particular, sensor_nh, gravity_nh,
# and calibration_nh are allowed here until Task 3 introduces typed readers.

if(VIOLATIONS)
  list(JOIN VIOLATIONS "\n  - " VIOLATION_TEXT)
  message(FATAL_ERROR
    "Sensor robot-profile consumer contract violations:\n  - ${VIOLATION_TEXT}"
  )
endif()

message(STATUS "Sensor robot-profile consumer contract passed")
