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

read_contract_file(CONTROLLER_HEADER
  "${SOURCE_ROOT}/include/space_assembly_control/controller.h"
  "Controller header"
)
read_contract_file(CONTROLLER_SOURCE
  "${SOURCE_ROOT}/src/controller.cpp"
  "Controller source"
)
read_contract_file(RUNTIME_HEADER
  "${SOURCE_ROOT}/include/space_assembly_control/controller_runtime.h"
  "ControllerRuntime header"
)
read_contract_file(RUNTIME_SOURCE
  "${SOURCE_ROOT}/src/controller_runtime.cpp"
  "ControllerRuntime source"
)

require_contract_match("${CONTROLLER_HEADER}"
  "space_assembly_common/robot_profile\.h"
  "Controller robot-profile include"
)
require_contract_match("${CONTROLLER_HEADER}"
  "RobotKinematicsProfile[ \t\r\n]+robot_profile_;"
  "Controller-owned immutable robot profile"
)
require_contract_match("${CONTROLLER_HEADER}"
  "std::string[ \t\r\n]+robot_config_ns_;"
  "Controller robot-config namespace ownership"
)
forbid_contract_match("${CONTROLLER_HEADER}" "std::string[ \t\r\n]+arm_id_;"
  "duplicated Controller arm id member"
)
forbid_contract_match("${CONTROLLER_HEADER}" "TcpFrameConfig[ \t\r\n]+tcp_frame_;"
  "duplicated Controller TCP member"
)

foreach(REQUIRED_CONTROLLER_TOKEN
    robot_config_ns
    validateAbsoluteRobotConfigNamespace
    loadRobotKinematicsProfile)
  require_contract_match("${CONTROLLER_SOURCE}" "${REQUIRED_CONTROLLER_TOKEN}"
    "Controller startup token ${REQUIRED_CONTROLLER_TOKEN}"
  )
endforeach()
string(REGEX MATCHALL "loadRobotKinematicsProfile[ \t\r\n]*\\("
  ROBOT_PROFILE_LOADS "${CONTROLLER_SOURCE}")
list(LENGTH ROBOT_PROFILE_LOADS ROBOT_PROFILE_LOAD_COUNT)
if(NOT ROBOT_PROFILE_LOAD_COUNT EQUAL 1)
  list(APPEND VIOLATIONS
    "expected exactly one Controller robot-profile load, found ${ROBOT_PROFILE_LOAD_COUNT}"
  )
endif()
require_contract_match("${CONTROLLER_SOURCE}"
  "runtime_[.]init[ \t\r\n]*[(][ \t\r\n]*node_handle,[ \t\r\n]*robot_profile_,"
  "ControllerRuntime initialization from the immutable robot profile"
)
require_contract_match("${CONTROLLER_SOURCE}"
  "robot_profile_[.]tcp[.]transform_ee_tcp"
  "model conversion from profile TCP"
)
require_contract_match("${CONTROLLER_SOURCE}"
  "robot_profile_[.]arm_id[ \t\r\n]*[+][ \t\r\n]*\"_model\""
  "model handle name from profile arm id"
)
require_contract_match("${CONTROLLER_SOURCE}"
  "robot_profile_[.]arm_id[ \t\r\n]*[+][ \t\r\n]*\"_robot\""
  "state handle name from profile arm id"
)
require_contract_match("${CONTROLLER_SOURCE}"
  "initHandles[ \t\r\n]*[(][ \t\r\n]*robot_hw,[ \t\r\n]*robot_profile_[.]joint_names"
  "joint handles from profile joint names"
)

require_contract_match("${RUNTIME_HEADER}"
  "space_assembly_common/robot_profile\\.h"
  "ControllerRuntime robot-profile include"
)
require_contract_match("${RUNTIME_HEADER}"
  "init[ \t\r\n]*[(][^;]*RobotKinematicsProfile[^;]*ControllerIdentity"
  "ControllerRuntime immutable robot-profile init API"
)
require_contract_match("${RUNTIME_SOURCE}"
  "base_frame_id_[ \t\r\n]*=[ \t\r\n]*robot_profile[.]base_frame_id"
  "runtime base frame from robot profile"
)
require_contract_match("${RUNTIME_SOURCE}"
  "home_joint_position_[ \t\r\n]*=[ \t\r\n]*robot_profile[.]home_joint_position"
  "runtime home joints from robot profile"
)

foreach(SOURCE_CONTENT CONTROLLER_SOURCE RUNTIME_SOURCE)
  forbid_contract_match("${${SOURCE_CONTENT}}"
    "readTcpFrameParameters[ \t\r\n]*[(]"
    "${SOURCE_CONTENT} deprecated default TCP reader"
  )
endforeach()
forbid_contract_match("${CONTROLLER_SOURCE}"
  "getParam[ \t\r\n]*[(][ \t\r\n]*\"(arm_id|joint_names)\""
  "Controller hardware arm/joint parameter reads"
)
forbid_contract_match("${RUNTIME_SOURCE}"
  "getParam[ \t\r\n]*[(][ \t\r\n]*\"base_frame_id\""
  "ControllerRuntime hardware base-frame parameter read"
)
forbid_contract_match("${RUNTIME_SOURCE}" "homepos"
  "ControllerRuntime legacy controller/homepos path"
)
forbid_contract_match("${RUNTIME_HEADER};${RUNTIME_SOURCE}"
  "has_home_joint_position_"
  "startup-joint fallback in canonical runtime"
)
forbid_contract_match("${RUNTIME_SOURCE}" "loadRobotKinematicsProfile"
  "second robot-profile load inside ControllerRuntime"
)

if(VIOLATIONS)
  list(JOIN VIOLATIONS "\n  - " VIOLATION_TEXT)
  message(FATAL_ERROR
    "Controller robot-profile contract violations:\n  - ${VIOLATION_TEXT}"
  )
endif()

message(STATUS "Controller robot-profile contract passed")
