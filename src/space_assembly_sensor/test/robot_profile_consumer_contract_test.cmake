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
read_contract_file(FT_SAMPLE_PAIRER_HEADER
  "${SOURCE_ROOT}/include/space_assembly_sensor/ft_sample_pairer.h"
  "FT sample-pairer public header"
)
read_contract_file(FT_SAMPLE_PAIRER_SOURCE
  "${SOURCE_ROOT}/src/ft_sample_pairer.cpp"
  "FT sample-pairer source"
)
read_contract_file(FT_SAMPLE_PAIRER_TEST
  "${SOURCE_ROOT}/test/ft_sample_pairer_test.cpp"
  "FT sample-pairer GTest"
)
read_contract_file(FT_WRENCH_FILTER_HEADER
  "${SOURCE_ROOT}/include/space_assembly_sensor/ft_wrench_filter.h"
  "FT wrench-filter public header"
)
read_contract_file(FT_WRENCH_FILTER_SOURCE
  "${SOURCE_ROOT}/src/ft_wrench_filter.cpp"
  "FT wrench-filter source"
)
read_contract_file(FT_WRENCH_FILTER_TEST
  "${SOURCE_ROOT}/test/ft_wrench_filter_test.cpp"
  "FT wrench-filter GTest"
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

foreach(REQUIRED_CALIBRATOR_MIGRATION_TOKEN
    legacy_config_ns
    override_config_ns
    selected_config_nh)
  require_contract_match("${CALIBRATOR_SOURCE}"
    "${REQUIRED_CALIBRATOR_MIGRATION_TOKEN}"
    "FT calibrator migration token ${REQUIRED_CALIBRATOR_MIGRATION_TOKEN}"
  )
endforeach()
foreach(REQUIRED_CONTACT_MIGRATION_TOKEN
    legacy_config_ns
    selected_config_nh)
  require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
    "${REQUIRED_CONTACT_MIGRATION_TOKEN}"
    "FT contact publisher migration token ${REQUIRED_CONTACT_MIGRATION_TOKEN}"
  )
endforeach()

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
require_contract_match("${RAW_PUBLISHER_SOURCE}"
  "space_assembly_msgs::FtWrenchStamped"
  "raw publisher independent-identity FT message"
)
require_contract_match("${RAW_PUBLISHER_SOURCE}"
  "source_frame_number[ \t\r\n]*=[ \t\r\n]*frame_number"
  "raw publisher full-width SDK frame-number mapping"
)
forbid_contract_match("${RAW_PUBLISHER_SOURCE}"
  "header[.]seq[ \t\r\n]*="
  "raw publisher use of roscpp-owned Header.seq as source identity"
)
forbid_contract_match("${RAW_PUBLISHER_SOURCE}"
  "source_frame_number[ \t\r\n]*=[^;]*total_bytes"
  "raw publisher total-bytes source identity"
)

foreach(REQUIRED_CONTACT_INTERFACE raw_wrench contact_wrench)
  require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
    "interface_names[.]${REQUIRED_CONTACT_INTERFACE}"
    "contact publisher ${REQUIRED_CONTACT_INTERFACE} interface"
  )
endforeach()
foreach(PAIRER_CONSUMER_SOURCE CONTACT_PUBLISHER_SOURCE CALIBRATOR_SOURCE)
  foreach(REQUIRED_PAIRER_TOKEN
      space_assembly_sensor/ft_sample_pairer[.]h
      FtSamplePairer
      addRaw
      addState
      takeNext
      steady_clock::now)
    require_contract_match("${${PAIRER_CONSUMER_SOURCE}}"
      "${REQUIRED_PAIRER_TOKEN}"
      "${PAIRER_CONSUMER_SOURCE} pairer token ${REQUIRED_PAIRER_TOKEN}"
    )
  endforeach()
endforeach()
require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "header[ \t\r\n]*=[ \t\r\n]*[^;]*raw[^;]*header"
  "contact publisher raw-header copy"
)
require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "source_frame_number[ \t\r\n]*=[ \t\r\n]*[^;]*raw[^;]*source_frame_number"
  "contact publisher hardware-frame identity copy"
)
require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "advertise[ \t\r\n]*<[ \t\r\n]*space_assembly_msgs::FtWrenchStamped"
  "contact publisher independent-identity FT output type"
)
require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "header[.]frame_id[ \t\r\n]*=[ \t\r\n]*output_frame_id_"
  "contact publisher canonical output-frame replacement"
)
require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "space_assembly_sensor/ft_wrench_filter[.]h"
  "contact publisher physical wrench-filter include"
)
require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "FtWrenchFilter"
  "contact publisher physical wrench-filter use"
)
require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "compensateFtSensorWrenchChecked[ \t\r\n]*[(]"
  "contact publisher checked transactional compensation"
)
require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "param[^;]*[\"]filter_cutoff_hz[\"]"
  "contact publisher physical filter-cutoff read"
)
foreach(LEGACY_FILTER_KEY filter_alpha publish_rate)
  require_contract_match("${CONTACT_PUBLISHER_SOURCE}"
    "hasParam[ \t\r\n]*[(][ \t\r\n]*[\"]${LEGACY_FILTER_KEY}[\"]"
    "contact publisher fail-closed ${LEGACY_FILTER_KEY} detection"
  )
  forbid_contract_match("${CONTACT_PUBLISHER_SOURCE}"
    "(param|getParam)[^;]*[\"]${LEGACY_FILTER_KEY}[\"]"
    "contact publisher legacy ${LEGACY_FILTER_KEY} value read"
  )
endforeach()
forbid_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "(createTimer|createSteadyTimer|ros::Timer|ros::SteadyTimer|timerCallback)"
  "contact publisher cached-data timer"
)
forbid_contract_match("${CONTACT_PUBLISHER_SOURCE}"
  "header[.]stamp[ \t\r\n]*=[ \t\r\n]*ros::Time::now"
  "contact publisher output stamp rewritten with now"
)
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
require_contract_match("${CALIBRATOR_SOURCE}"
  "LatestMessages[ \t\r\n]+latest_messages[ \t\r\n]*[(][ \t\r\n]*mount_profile[.]sensor_frame_id[ \t\r\n]*[)]"
  "calibrator canonical sensor-frame injection"
)
require_contract_match("${CALIBRATOR_SOURCE}"
  "message->header[.]frame_id[ \t\r\n]*!=[ \t\r\n]*sensor_frame_id_"
  "calibrator exact raw sensor-frame rejection"
)
require_contract_match("${CALIBRATOR_SOURCE}"
  "const[ \t\r\n]+std::string[ \t\r\n]+sensor_frame_id_"
  "calibrator immutable canonical sensor-frame member"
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
foreach(REQUIRED_TEST_MAIN_TOKEN
    "int[ \t\r\n]+main[ \t\r\n]*[(]"
    "testing::InitGoogleTest[ \t\r\n]*[(]"
    "RUN_ALL_TESTS[ \t\r\n]*[(]")
  require_contract_match("${FT_PROFILE_TEST}"
    "${REQUIRED_TEST_MAIN_TOKEN}"
    "FT sensor profile GTest explicit main token ${REQUIRED_TEST_MAIN_TOKEN}"
  )
endforeach()

foreach(REQUIRED_PAIRER_API_TOKEN
    FtPairingLimits FtIngressStatus FtPairStatus FtSamplePair FtSamplePairer
    source_epoch reset_filter max_state_samples
    space_assembly_msgs/FtWrenchStamped[.]h)
  require_contract_match("${FT_SAMPLE_PAIRER_HEADER}"
    "${REQUIRED_PAIRER_API_TOKEN}"
    "FT sample-pairer API token ${REQUIRED_PAIRER_API_TOKEN}"
  )
endforeach()
foreach(REQUIRED_FILTER_API_TOKEN FtWrenchFilter valid reset)
  require_contract_match("${FT_WRENCH_FILTER_HEADER}"
    "${REQUIRED_FILTER_API_TOKEN}"
    "FT wrench-filter API token ${REQUIRED_FILTER_API_TOKEN}"
  )
endforeach()
require_contract_match("${SENSOR_CMAKE}"
  "src/ft_sensor_profile[.]cpp"
  "ft_sensor_profile library source"
)
foreach(REQUIRED_SENSOR_SOURCE
    src/ft_sample_pairer[.]cpp
    src/ft_wrench_filter[.]cpp)
  require_contract_match("${SENSOR_CMAKE}"
    "${REQUIRED_SENSOR_SOURCE}"
    "sensor library source ${REQUIRED_SENSOR_SOURCE}"
  )
endforeach()
foreach(NEW_TEST_TARGET ft_sample_pairer_test ft_wrench_filter_test)
  require_contract_match("${SENSOR_CMAKE}"
    "catkin_add_gtest[ \t\r\n]*[(][ \t\r\n]*${NEW_TEST_TARGET}[ \t\r\n]+test/${NEW_TEST_TARGET}[.]cpp"
    "${NEW_TEST_TARGET} catkin GTest target"
  )
  require_contract_match("${SENSOR_CMAKE_LITERAL}"
    "target_link_libraries[ \t\r\n]*[(][ \t\r\n]*${NEW_TEST_TARGET}[^)]*<DOLLAR>[{]PROJECT_NAME[}]"
    "${NEW_TEST_TARGET} sensor-library linkage"
  )
  require_contract_match("${SENSOR_CMAKE}"
    "target_compile_features[ \t\r\n]*[(][ \t\r\n]*${NEW_TEST_TARGET}[ \t\r\n]+PRIVATE[ \t\r\n]+cxx_std_17"
    "${NEW_TEST_TARGET} C++17 compile feature"
  )
  require_contract_match("${SENSOR_CMAKE_LITERAL}"
    "add_dependencies[ \t\r\n]*[(][ \t\r\n]*${NEW_TEST_TARGET}[^)]*<DOLLAR>[{]catkin_EXPORTED_TARGETS[}]"
    "${NEW_TEST_TARGET} generated-message dependency"
  )
endforeach()
require_contract_match("${SENSOR_CMAKE}" "xmlrpcpp"
  "sensor xmlrpcpp CMake dependency"
)
require_contract_match("${SENSOR_CMAKE}" "space_assembly_msgs"
  "sensor FT message CMake dependency"
)
require_contract_match("${SENSOR_CMAKE}" "DEPENDS[ \\t\\r\\n]+Eigen3"
  "sensor Eigen3 export"
)
require_contract_match("${SENSOR_PACKAGE}" "<depend>xmlrpcpp</depend>"
  "sensor xmlrpcpp package dependency"
)
require_contract_match("${SENSOR_PACKAGE}" "space_assembly_msgs"
  "sensor FT message package dependency"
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
