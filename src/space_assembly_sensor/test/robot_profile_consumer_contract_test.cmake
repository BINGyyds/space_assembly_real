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

foreach(INTERFACE_SOURCE_VARIABLE
    CALIBRATOR_SOURCE CONTACT_PUBLISHER_SOURCE RAW_PUBLISHER_SOURCE)
  foreach(REQUIRED_INTERFACE_TOKEN
      space_assembly_common/interface_names[.]h
      interface_namespace
      makeInterfaceNames
      public_node_handle)
    require_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
      "${REQUIRED_INTERFACE_TOKEN}"
      "${INTERFACE_SOURCE_VARIABLE} interface token ${REQUIRED_INTERFACE_TOKEN}"
    )
  endforeach()

  string(REGEX MATCHALL "makeInterfaceNames[ \t\r\n]*[(]"
    INTERFACE_RESOLVER_CALLS "${${INTERFACE_SOURCE_VARIABLE}}")
  list(LENGTH INTERFACE_RESOLVER_CALLS INTERFACE_RESOLVER_CALL_COUNT)
  if(NOT INTERFACE_RESOLVER_CALL_COUNT EQUAL 1)
    list(APPEND VIOLATIONS
      "expected exactly one ${INTERFACE_SOURCE_VARIABLE} interface resolution, found ${INTERFACE_RESOLVER_CALL_COUNT}"
    )
  endif()

  string(REGEX MATCHALL
    "private_nh[.]param<std::string>[ \t\r\n]*[(][ \t\r\n]*[\"]interface_namespace[\"][^;]*[\"]/space_assembly[\"]"
    INTERFACE_PARAM_READS "${${INTERFACE_SOURCE_VARIABLE}}")
  list(LENGTH INTERFACE_PARAM_READS INTERFACE_PARAM_READ_COUNT)
  if(NOT INTERFACE_PARAM_READ_COUNT EQUAL 1)
    list(APPEND VIOLATIONS
      "expected exactly one ${INTERFACE_SOURCE_VARIABLE} private interface_namespace default read, found ${INTERFACE_PARAM_READ_COUNT}"
    )
  endif()
  require_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
    "ros::NodeHandle[ \t]+public_node_handle[ \t]*[(][ \t]*interface_namespace[ \t]*[)]"
    "${INTERFACE_SOURCE_VARIABLE} rooted public business handle"
  )

  forbid_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
    "ros::NodeHandle[ \t]+topics_nh"
    "${INTERFACE_SOURCE_VARIABLE} private business-topic namespace"
  )
  foreach(FORBIDDEN_TOPIC_KEY
      raw_wrench_topic state_topic output_topic raw_wrench state output)
    forbid_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
      "param[^;]*[\"]${FORBIDDEN_TOPIC_KEY}[\"]"
      "${INTERFACE_SOURCE_VARIABLE} private ${FORBIDDEN_TOPIC_KEY} topic key"
    )
  endforeach()
  forbid_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
    "[\"]/space_assembly/"
    "${INTERFACE_SOURCE_VARIABLE} hard-coded public interface"
  )
  forbid_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
    "/franka_state_controller/franka_states"
    "${INTERFACE_SOURCE_VARIABLE} absolute Franka-state interface"
  )
endforeach()

require_contract_match("${RAW_PUBLISHER_SOURCE}"
  "interface_names[.]raw_wrench"
  "raw publisher canonical raw-wrench interface"
)
require_contract_match("${RAW_PUBLISHER_SOURCE}"
  "public_node_handle[.]advertise[^;]*interface_names[.]raw_wrench"
  "raw publisher public raw-wrench advertise"
)
require_contract_match("${RAW_PUBLISHER_SOURCE}" "publisher[.]getTopic"
  "raw publisher resolved-topic logging"
)

foreach(REQUIRED_CONTACT_INTERFACE raw_wrench contact_wrench)
  require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
    "interface_names[.]${REQUIRED_CONTACT_INTERFACE}"
    "contact publisher ${REQUIRED_CONTACT_INTERFACE} interface"
  )
endforeach()
require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "public_node_handle[.]subscribe[^;]*interface_names[.]raw_wrench"
  "contact publisher public raw-wrench subscription"
)
require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "public_node_handle[.]advertise[^;]*interface_names[.]contact_wrench"
  "contact publisher public contact-wrench advertise"
)
require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "nh[.]subscribe[ \t\r\n]*[(][ \t\r\n]*[\"]franka_states[\"]"
  "contact publisher remappable local Franka-state subscription"
)
foreach(REQUIRED_CONTACT_TOPIC_API
    wrench_subscriber[.]getTopic
    state_subscriber[.]getTopic
    publisher[.]getTopic)
  require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
    "${REQUIRED_CONTACT_TOPIC_API}"
    "contact publisher resolved topic API ${REQUIRED_CONTACT_TOPIC_API}"
  )
endforeach()

require_contract_match("${CALIBRATOR_SOURCE}"
  "interface_names[.]raw_wrench"
  "calibrator canonical raw-wrench interface"
)
require_contract_match("${CALIBRATOR_SOURCE}"
  "public_node_handle[.]subscribe[^;]*interface_names[.]raw_wrench"
  "calibrator public raw-wrench subscription"
)
require_contract_match("${CALIBRATOR_SOURCE}"
  "nh[.]subscribe[ \t\r\n]*[(][ \t\r\n]*[\"]franka_states[\"]"
  "calibrator remappable local Franka-state subscription"
)
foreach(REQUIRED_CALIBRATOR_TOPIC_API
    wrench_subscriber[.]getTopic state_subscriber[.]getTopic)
  require_contract_match("${CALIBRATOR_SOURCE}"
    "${REQUIRED_CALIBRATOR_TOPIC_API}"
    "calibrator resolved topic API ${REQUIRED_CALIBRATOR_TOPIC_API}"
  )
endforeach()
forbid_contract_match("${CALIBRATOR_SOURCE}" "output context"
  "calibrator output-topic pseudo-context log"
)
forbid_contract_match("${CALIBRATOR_SOURCE}" "output_topic"
  "calibrator obsolete output-topic variable"
)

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
