cmake_minimum_required(VERSION 3.10)

if(NOT DEFINED SOURCE_ROOT)
  message(FATAL_ERROR "SOURCE_ROOT is required")
endif()

function(read_required output path label)
  if(NOT EXISTS "${path}")
    message(FATAL_ERROR "missing ${label}: ${path}")
  endif()
  file(READ "${path}" contents)
  set(${output} "${contents}" PARENT_SCOPE)
endfunction()

function(require_match contents pattern label)
  if(NOT "${contents}" MATCHES "${pattern}")
    message(FATAL_ERROR "${label}: required pattern not found: ${pattern}")
  endif()
endfunction()

function(forbid_match contents pattern label)
  if("${contents}" MATCHES "${pattern}")
    message(FATAL_ERROR "${label}: forbidden pattern remains: ${pattern}")
  endif()
endfunction()

read_required(SET_LOAD_SOURCE
  "${SOURCE_ROOT}/src/tools/set_franka_load.cpp" "set_franka_load source")
read_required(RUNTIME_CMAKE
  "${SOURCE_ROOT}/CMakeLists.txt" "runtime CMakeLists")
read_required(CONTROLLER_SOURCE
  "${SOURCE_ROOT}/../space_assembly_control/src/controller.cpp"
  "controller source")
read_required(COMMON_INTERFACES
  "${SOURCE_ROOT}/../space_assembly_common/include/space_assembly_common/interface_names.h"
  "public interface names")

foreach(token
    space_assembly_runtime/collision_profile[.]h
    space_assembly_msgs/HardwareSafetyStatus[.]h
    space_assembly_common/interface_names[.]h
    collision_config_ns
    interface_namespace
    parseCollisionProfile
    parseRobotKinematicsProfile
    makeInterfaceNames
    lower_torque_thresholds_acceleration
    upper_torque_thresholds_acceleration
    lower_torque_thresholds_nominal
    upper_torque_thresholds_nominal
    lower_force_thresholds_acceleration
    upper_force_thresholds_acceleration
    lower_force_thresholds_nominal
    upper_force_thresholds_nominal
    advertiseService
    hardware_safety_status
    ros::spin)
  require_match("${SET_LOAD_SOURCE}" "${token}"
    "set_franka_load startup gate token ${token}")
endforeach()

foreach(forbidden
    controller_manager_msgs
    LoadController
    SwitchController
    start_controller
    fillArray
    collision_behavior
    configure
    ros::param
    setParam)
  forbid_match("${SET_LOAD_SOURCE}" "${forbidden}"
    "set_franka_load obsolete bypass/controller token ${forbidden}")
endforeach()
forbid_match("${SET_LOAD_SOURCE}"
  "(^|[^A-Za-z0-9_])torque_threshold([^A-Za-z0-9_]|$)"
  "set_franka_load obsolete scalar torque threshold")
forbid_match("${SET_LOAD_SOURCE}"
  "(^|[^A-Za-z0-9_])force_threshold([^A-Za-z0-9_]|$)"
  "set_franka_load obsolete scalar force threshold")

string(REGEX MATCHALL "client[.]call[ \t\r\n]*[(][ \t\r\n]*service[ \t\r\n]*[)]"
  HARDWARE_SERVICE_CALLS "${SET_LOAD_SOURCE}")
list(LENGTH HARDWARE_SERVICE_CALLS HARDWARE_SERVICE_CALL_COUNT)
if(NOT HARDWARE_SERVICE_CALL_COUNT EQUAL 2)
  message(FATAL_ERROR
    "set_franka_load must make exactly two checked hardware service calls; found ${HARDWARE_SERVICE_CALL_COUNT}")
endif()
string(REGEX MATCHALL "service[.]response[.]success"
  HARDWARE_RESPONSE_CHECKS "${SET_LOAD_SOURCE}")
list(LENGTH HARDWARE_RESPONSE_CHECKS HARDWARE_RESPONSE_CHECK_COUNT)
if(NOT HARDWARE_RESPONSE_CHECK_COUNT EQUAL 2)
  message(FATAL_ERROR
    "set_franka_load must check both hardware response.success fields; found ${HARDWARE_RESPONSE_CHECK_COUNT}")
endif()

string(FIND "${SET_LOAD_SOURCE}" "int main" MAIN_OFFSET)
if(MAIN_OFFSET LESS 0)
  message(FATAL_ERROR "set_franka_load main function is missing")
endif()
string(SUBSTRING "${SET_LOAD_SOURCE}" ${MAIN_OFFSET} -1 MAIN_SOURCE)
string(FIND "${MAIN_SOURCE}" "applyFrankaLoad" LOAD_APPLY_OFFSET)
string(FIND "${MAIN_SOURCE}" "applyCollisionProfile" COLLISION_APPLY_OFFSET)
string(FIND "${MAIN_SOURCE}" "advertiseService" STATUS_ADVERTISE_OFFSET)
string(FIND "${MAIN_SOURCE}" "ros::spin" SPIN_OFFSET)
if(LOAD_APPLY_OFFSET LESS 0 OR COLLISION_APPLY_OFFSET LESS 0 OR
   STATUS_ADVERTISE_OFFSET LESS 0 OR SPIN_OFFSET LESS 0 OR
   NOT LOAD_APPLY_OFFSET LESS COLLISION_APPLY_OFFSET OR
   NOT COLLISION_APPLY_OFFSET LESS STATUS_ADVERTISE_OFFSET OR
   NOT STATUS_ADVERTISE_OFFSET LESS SPIN_OFFSET)
  message(FATAL_ERROR
    "set_franka_load must apply load, apply collision, advertise live status, then spin in that order")
endif()

foreach(token
    space_assembly_msgs/HardwareSafetyStatus[.]h
    hardware_safety_status_matcher[.]h
    collision_config_ns
    hardware_safety_status
    waitForService
    serviceClient
    makeHardwareSafetyExpectationFromSelection
    matchHardwareSafetyStatus)
  require_match("${CONTROLLER_SOURCE}" "${token}"
    "controller hardware-safety gate token ${token}")
endforeach()

string(FIND "${CONTROLLER_SOURCE}" "bool Controller::init" CONTROLLER_INIT_OFFSET)
string(FIND "${CONTROLLER_SOURCE}" "void Controller::starting" CONTROLLER_START_OFFSET)
if(CONTROLLER_INIT_OFFSET LESS 0 OR CONTROLLER_START_OFFSET LESS 0 OR
   NOT CONTROLLER_INIT_OFFSET LESS CONTROLLER_START_OFFSET)
  message(FATAL_ERROR "unable to isolate Controller::init")
endif()
math(EXPR CONTROLLER_INIT_LENGTH
  "${CONTROLLER_START_OFFSET} - ${CONTROLLER_INIT_OFFSET}")
string(SUBSTRING "${CONTROLLER_SOURCE}" ${CONTROLLER_INIT_OFFSET}
  ${CONTROLLER_INIT_LENGTH} CONTROLLER_INIT_SOURCE)
string(FIND "${CONTROLLER_INIT_SOURCE}" "loadParameters" LOAD_PARAMETERS_OFFSET)
string(FIND "${CONTROLLER_INIT_SOURCE}" "verifyHardwareSafetyStatus" SAFETY_GATE_OFFSET)
string(FIND "${CONTROLLER_INIT_SOURCE}" "make_unique<ControllerCore>" CORE_OFFSET)
if(LOAD_PARAMETERS_OFFSET LESS 0 OR SAFETY_GATE_OFFSET LESS 0 OR
   CORE_OFFSET LESS 0 OR
   NOT LOAD_PARAMETERS_OFFSET LESS SAFETY_GATE_OFFSET OR
   NOT SAFETY_GATE_OFFSET LESS CORE_OFFSET)
  message(FATAL_ERROR
    "Controller::init must load selections, verify live hardware safety, then construct control state")
endif()

require_match("${COMMON_INTERFACES}" "hardware_safety_status"
  "canonical hardware-safety service endpoint")
require_match("${RUNTIME_CMAKE}"
  "add_library[ \t\r\n]*[(][ \t\r\n]*space_assembly_runtime_collision"
  "collision-profile library wiring")
require_match("${RUNTIME_CMAKE}"
  "catkin_add_gtest[ \t\r\n]*[(][ \t\r\n]*collision_profile_test"
  "collision-profile GTest wiring")

message(STATUS "Hardware safety startup contract passed")
