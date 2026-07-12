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

macro(require_typed_sensor_consumer SOURCE_VARIABLE CONSUMER_NAME LOADER)
  require_contract_match("${${SOURCE_VARIABLE}}"
    "space_assembly_sensor/ft_sensor_profile[.]h"
    "${CONSUMER_NAME} typed FT profile include"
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
    "${LOADER}"
    "${CONSUMER_NAME} ${LOADER} call"
  )

  string(REGEX MATCHALL "${LOADER}[ \\t\\r\\n]*[(]"
    PROFILE_LOADS "${${SOURCE_VARIABLE}}")
  list(LENGTH PROFILE_LOADS PROFILE_LOAD_COUNT)
  if(NOT PROFILE_LOAD_COUNT EQUAL 1)
    list(APPEND VIOLATIONS
      "expected exactly one ${CONSUMER_NAME} typed sensor-profile load, found ${PROFILE_LOAD_COUNT}"
    )
  endif()

  forbid_contract_match("${${SOURCE_VARIABLE}}"
    "loadRobotKinematicsProfile[ \\t\\r\\n]*[(]"
    "${CONSUMER_NAME} second robot-profile snapshot"
  )
  forbid_contract_match("${${SOURCE_VARIABLE}}"
    "ros::NodeHandle[ \\t]+tcp_nh[ \\t]*[(][ \\t]*frames_nh"
    "${CONSUMER_NAME} legacy frames/tcp namespace"
  )
  forbid_contract_match("${${SOURCE_VARIABLE}}"
    "ros::NodeHandle[ \\t]+(sensor_nh|gravity_nh|calibration_nh)"
    "${CONSUMER_NAME} legacy physical parameter namespace"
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
read_contract_file(RAW_PUBLISHER_SOURCE
  "${SOURCE_ROOT}/src/ft_sensor_raw_publisher.cpp"
  "FT sensor raw publisher source"
)
read_contract_file(SENSOR_CMAKE
  "${SOURCE_ROOT}/CMakeLists.txt"
  "sensor CMakeLists"
)
read_contract_file(SENSOR_PACKAGE
  "${SOURCE_ROOT}/package.xml"
  "sensor package manifest"
)
read_contract_file(FT_PROFILE_TEST
  "${SOURCE_ROOT}/test/ft_sensor_profile_test.cpp"
  "FT sensor profile pure-parser GTest"
)
# Macro arguments are textually substituted, so protect CMake variable markers
# before matching the literal target linkage below.
string(REPLACE "$" "<DOLLAR>" SENSOR_CMAKE_LITERAL "${SENSOR_CMAKE}")

require_typed_sensor_consumer(CALIBRATOR_SOURCE "ft_sensor_calibrator"
  "loadFtSensorMountProfile")
require_typed_sensor_consumer(CONTACT_PUBLISHER_SOURCE
  "ft_sensor_contact_wrench_publisher" "loadFtSensorProfile")
require_typed_sensor_consumer(RAW_PUBLISHER_SOURCE "ft_sensor_raw_publisher"
  "loadFtSensorMountProfile")

require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "validateFtSensorCompensationReadiness"
  "contact publisher compensation-readiness gate"
)
require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "header[.]frame_id[^;]*sensor_frame_id|sensor_frame_id[^;]*header[.]frame_id"
  "contact publisher raw sensor-frame check"
)
require_contract_match("${RAW_PUBLISHER_SOURCE}"
  "sensor_frame_id"
  "raw publisher canonical frame use"
)
require_contract_match("${SENSOR_CMAKE_LITERAL}"
  "target_link_libraries[ \\t\\r\\n]*[(][ \\t\\r\\n]*ft_sensor_raw_publisher[^)]*<DOLLAR>[{]PROJECT_NAME[}]"
  "ft_sensor_raw_publisher link to the typed sensor-profile library"
)
forbid_contract_match("${RAW_PUBLISHER_SOURCE}"
  "private_nh[.]param[^;]*\"frame_id\""
  "raw publisher frame-id scalar parameter"
)
forbid_contract_match("${FT_PROFILE_TEST}" "ros/node_handle[.]h"
  "ROS NodeHandle include in pure FT profile GTest"
)
forbid_contract_match("${FT_PROFILE_TEST}" "ros::NodeHandle"
  "ROS NodeHandle use in pure FT profile GTest"
)
require_contract_match("${SENSOR_CMAKE}"
  "src/ft_sensor_profile[.]cpp"
  "ft_sensor_profile library source"
)
require_contract_match("${SENSOR_CMAKE}" "xmlrpcpp"
  "sensor xmlrpcpp CMake dependency"
)
require_contract_match("${SENSOR_CMAKE}" "DEPENDS[ \\t\\r\\n]+Eigen3"
  "sensor Eigen3 export"
)
require_contract_match("${SENSOR_PACKAGE}" "<depend>xmlrpcpp</depend>"
  "sensor xmlrpcpp package dependency"
)
require_contract_match("${SENSOR_PACKAGE}" "<build_depend>eigen</build_depend>"
  "sensor Eigen build dependency"
)
require_contract_match("${SENSOR_PACKAGE}"
  "<build_export_depend>eigen</build_export_depend>"
  "sensor Eigen export dependency"
)

if(VIOLATIONS)
  list(JOIN VIOLATIONS "\n  - " VIOLATION_TEXT)
  message(FATAL_ERROR
    "Sensor robot-profile consumer contract violations:\n  - ${VIOLATION_TEXT}"
  )
endif()

message(STATUS "Sensor robot-profile consumer contract passed")
