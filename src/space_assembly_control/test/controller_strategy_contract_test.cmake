cmake_minimum_required(VERSION 3.10)

if(NOT DEFINED SOURCE_ROOT)
  get_filename_component(TEST_DIRECTORY "${CMAKE_CURRENT_LIST_FILE}" DIRECTORY)
  get_filename_component(SOURCE_ROOT "${TEST_DIRECTORY}" DIRECTORY)
endif()
get_filename_component(SOURCE_ROOT "${SOURCE_ROOT}" ABSOLUTE)
get_filename_component(SRC_ROOT "${SOURCE_ROOT}" DIRECTORY)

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
read_contract_file(ADAPTER_HEADER
  "${SOURCE_ROOT}/include/space_assembly_control/compliance_frame_adapter.h"
  "compliance-frame adapter header"
)
read_contract_file(ADAPTER_SOURCE
  "${SOURCE_ROOT}/src/compliance_frame_adapter.cpp"
  "compliance-frame adapter source"
)
read_contract_file(RUNTIME_HEADER
  "${SOURCE_ROOT}/include/space_assembly_control/controller_runtime.h"
  "ControllerRuntime header"
)
read_contract_file(RUNTIME_SOURCE
  "${SOURCE_ROOT}/src/controller_runtime.cpp"
  "ControllerRuntime source"
)
read_contract_file(RUNTIME_CONFIG_SOURCE
  "${SOURCE_ROOT}/src/controller_runtime_configuration.cpp"
  "strict ControllerRuntime configuration source"
)
read_contract_file(CONTROL_CMAKE
  "${SOURCE_ROOT}/CMakeLists.txt"
  "control CMakeLists"
)
read_contract_file(STATUS_MESSAGE
  "${SRC_ROOT}/space_assembly_msgs/msg/ControllerStatus.msg"
  "ControllerStatus message"
)
read_contract_file(DIAGNOSTICS_MESSAGE
  "${SRC_ROOT}/space_assembly_msgs/msg/ControllerDiagnostics.msg"
  "ControllerDiagnostics message"
)
read_contract_file(CONTROL_LAUNCH
  "${SRC_ROOT}/space_assembly_bringup/launch/control_stack.launch"
  "control-stack launch"
)
read_contract_file(PLUGIN_XML
  "${SOURCE_ROOT}/space_assembly_control_plugins.xml"
  "controller plugin XML"
)
read_contract_file(CLASSICAL_PROFILE
  "${SRC_ROOT}/space_assembly_bringup/config/controllers/classical_default.yaml"
  "classical controller profile"
)
read_contract_file(SE3_PROFILE
  "${SRC_ROOT}/space_assembly_bringup/config/controllers/se3_default.yaml"
  "SE(3) controller profile"
)

require_contract_match("${CONTROLLER_HEADER}"
  "ResolvedControllerConfiguration[ \t\r\n]+configuration_;"
  "resolved controller configuration ownership"
)
require_contract_match("${CONTROLLER_HEADER}"
  "unique_ptr<ComplianceFrameAdapter>[ \t\r\n]+frame_adapter_;"
  "single compliance-frame adapter ownership"
)
forbid_contract_match("${CONTROLLER_HEADER}" "impedance_type_"
  "legacy runtime algorithm enum"
)
forbid_contract_match("${CONTROLLER_HEADER}"
  "native_(stiffness|damping)_"
  "legacy native gain members"
)

foreach(REQUIRED_SOURCE_TOKEN
    controller_config_ns
    advanced_config_ns
    validateAbsoluteControllerNamespace
    loadControllerConfiguration
    makeImpedanceAlgorithm
    buildImpedanceInput)
  require_contract_match("${CONTROLLER_SOURCE}" "${REQUIRED_SOURCE_TOKEN}"
    "Controller startup/update token ${REQUIRED_SOURCE_TOKEN}"
  )
endforeach()
require_contract_match("${CONTROLLER_SOURCE}"
  "override_config_ns"
  "isolated startup override namespace selection"
)
foreach(LEGACY_SOURCE_TOKEN
    control_mode
    algorithm/impedance
    wrench_feedforward_scale
    translational_error_clip
    rotational_error_clip)
  forbid_contract_match("${CONTROLLER_SOURCE}" "${LEGACY_SOURCE_TOKEN}"
    "legacy Controller parser token ${LEGACY_SOURCE_TOKEN}"
  )
endforeach()
string(REGEX MATCHALL "makeImpedanceAlgorithm[ \t\r\n]*\\("
  FACTORY_CALLS "${CONTROLLER_SOURCE}")
list(LENGTH FACTORY_CALLS FACTORY_CALL_COUNT)
if(NOT FACTORY_CALL_COUNT EQUAL 1)
  list(APPEND VIOLATIONS
    "expected exactly one startup algorithm factory call, found ${FACTORY_CALL_COUNT}"
  )
endif()
string(REGEX MATCHALL "make_unique<ComplianceFrameAdapter>[ \t\r\n]*\\("
  ADAPTER_CONSTRUCTIONS "${CONTROLLER_SOURCE}")
list(LENGTH ADAPTER_CONSTRUCTIONS ADAPTER_CONSTRUCTION_COUNT)
if(NOT ADAPTER_CONSTRUCTION_COUNT EQUAL 1)
  list(APPEND VIOLATIONS
    "expected exactly one startup frame-adapter construction, found ${ADAPTER_CONSTRUCTION_COUNT}"
  )
endif()
string(REGEX MATCHALL "impedance_algorithm_->update[ \t\r\n]*\\("
  ALGORITHM_UPDATES "${CONTROLLER_SOURCE}")
list(LENGTH ALGORITHM_UPDATES ALGORITHM_UPDATE_COUNT)
if(NOT ALGORITHM_UPDATE_COUNT EQUAL 1)
  list(APPEND VIOLATIONS
    "expected exactly one selected-algorithm update call, found ${ALGORITHM_UPDATE_COUNT}"
  )
endif()
string(REGEX MATCHALL "decision\\.reset_algorithm" ACTIVE_RESET_FLAGS
  "${CONTROLLER_SOURCE}")
list(LENGTH ACTIVE_RESET_FLAGS ACTIVE_RESET_FLAG_COUNT)
string(REPLACE "\n" " " CONTROLLER_SOURCE_NORMALIZED
  "${CONTROLLER_SOURCE}")
string(REPLACE "\r" " " CONTROLLER_SOURCE_NORMALIZED
  "${CONTROLLER_SOURCE_NORMALIZED}")
string(REPLACE "\t" " " CONTROLLER_SOURCE_NORMALIZED
  "${CONTROLLER_SOURCE_NORMALIZED}")
if(NOT ACTIVE_RESET_FLAG_COUNT EQUAL 1 OR
   NOT CONTROLLER_SOURCE_NORMALIZED MATCHES
     "if *\\(decision\\.reset_algorithm\\) *\\{ *resetSelectedAlgorithm\\(\\); *\\}")
  list(APPEND VIOLATIONS
    "expected exactly one decision.reset_algorithm -> selected reset seam"
  )
endif()
string(REGEX MATCHALL "impedance_algorithm_->reset[ \t\r\n]*\\("
  SELECTED_ALGORITHM_RESETS "${CONTROLLER_SOURCE}")
list(LENGTH SELECTED_ALGORITHM_RESETS SELECTED_ALGORITHM_RESET_COUNT)
if(NOT SELECTED_ALGORITHM_RESET_COUNT EQUAL 1)
  list(APPEND VIOLATIONS
    "expected exactly one selected-algorithm reset call, found ${SELECTED_ALGORITHM_RESET_COUNT}"
  )
endif()

string(FIND "${CONTROLLER_SOURCE}" "void Controller::update" UPDATE_BEGIN)
string(FIND "${CONTROLLER_SOURCE}" "void Controller::stopping" UPDATE_END)
if(UPDATE_BEGIN LESS 0 OR UPDATE_END LESS 0 OR UPDATE_END LESS UPDATE_BEGIN)
  list(APPEND VIOLATIONS "unable to isolate Controller::update")
else()
  math(EXPR UPDATE_LENGTH "${UPDATE_END} - ${UPDATE_BEGIN}")
  string(SUBSTRING "${CONTROLLER_SOURCE}" ${UPDATE_BEGIN} ${UPDATE_LENGTH}
    UPDATE_PATH
  )
  foreach(FORBIDDEN_UPDATE_TOKEN
      "getParam"
      "[.]param"
      "make_unique"
      "makeImpedanceAlgorithm"
      "ComplianceFrameAdapter"
      "ROS_(ERROR|WARN|INFO|DEBUG|FATAL)"
      "std::string"
      "controller_config_ns"
      "advanced_config_ns"
      "collision_config_ns"
      "HardwareSafetyStatus"
      "waitForService"
      "serviceClient"
      "matchHardwareSafetyStatus")
    forbid_contract_match("${UPDATE_PATH}" "${FORBIDDEN_UPDATE_TOKEN}"
      "realtime update token ${FORBIDDEN_UPDATE_TOKEN}"
    )
  endforeach()
  string(REGEX MATCHALL "[+][+]deadline_overrun_count_"
    DEADLINE_OVERRUN_INCREMENTS "${UPDATE_PATH}")
  list(LENGTH DEADLINE_OVERRUN_INCREMENTS DEADLINE_OVERRUN_INCREMENT_COUNT)
  if(NOT DEADLINE_OVERRUN_INCREMENT_COUNT EQUAL 1)
    list(APPEND VIOLATIONS
      "Controller::update must count one deadline overrun per invalid period; found ${DEADLINE_OVERRUN_INCREMENT_COUNT} increments"
    )
  endif()
endif()

require_contract_match("${ADAPTER_HEADER}" "AdaptFunction"
  "constructor-selected immutable adapter policy"
)
forbid_contract_match("${ADAPTER_HEADER}"
  "(controller_type_|compliance_frame_)"
  "stored realtime type/frame switch state"
)
string(FIND "${ADAPTER_SOURCE}" "bool ComplianceFrameAdapter::adapt"
  ADAPT_BEGIN)
if(ADAPT_BEGIN LESS 0)
  list(APPEND VIOLATIONS "unable to isolate ComplianceFrameAdapter::adapt")
else()
  string(SUBSTRING "${ADAPTER_SOURCE}" ${ADAPT_BEGIN} -1 ADAPT_PATH)
  foreach(FORBIDDEN_ADAPT_TOKEN switch controller_type_ compliance_frame_)
    forbid_contract_match("${ADAPT_PATH}" "${FORBIDDEN_ADAPT_TOKEN}"
      "realtime adapter token ${FORBIDDEN_ADAPT_TOKEN}"
    )
  endforeach()
endif()

string(FIND "${CONTROLLER_SOURCE}"
  "bool Controller::computeImpedanceCommand" COMPUTE_BEGIN)
string(FIND "${CONTROLLER_SOURCE}"
  "void Controller::resetSelectedAlgorithm" COMPUTE_END)
if(COMPUTE_BEGIN LESS 0 OR COMPUTE_END LESS 0 OR COMPUTE_END LESS COMPUTE_BEGIN)
  list(APPEND VIOLATIONS "unable to isolate realtime impedance seam")
else()
  math(EXPR COMPUTE_LENGTH "${COMPUTE_END} - ${COMPUTE_BEGIN}")
  string(SUBSTRING "${CONTROLLER_SOURCE}" ${COMPUTE_BEGIN} ${COMPUTE_LENGTH}
    COMPUTE_PATH
  )
  foreach(FORBIDDEN_COMPUTE_TOKEN
      "getParam"
      "[.]param"
      "make_unique"
      "makeImpedanceAlgorithm"
      "ROS_(ERROR|WARN|INFO|DEBUG|FATAL)"
      "std::string"
      "switch")
    forbid_contract_match("${COMPUTE_PATH}" "${FORBIDDEN_COMPUTE_TOKEN}"
      "realtime impedance token ${FORBIDDEN_COMPUTE_TOKEN}"
    )
  endforeach()
endif()

require_contract_match("${RUNTIME_HEADER}" "struct[ \t\r\n]+ControllerIdentity"
  "fixed ControllerRuntime identity input"
)
forbid_contract_match("${RUNTIME_HEADER};${RUNTIME_SOURCE}"
  "(set|switch)(ControllerType|ComplianceFrame|Controller|Frame)"
  "runtime controller/frame switching API"
)
require_contract_match("${RUNTIME_SOURCE}"
  "msg_\\.controller_profile_name[ \t\r\n]*=[ \t\r\n]*identity\\.controller_profile_name"
  "identity profile prefill during publisher initialization"
)
forbid_contract_match("${RUNTIME_SOURCE}"
  "legacy_(controller|impedance)_config_ns|override_config_ns|[.]param[ \t\r\n]*[(]"
  "runtime namespace re-read or permissive NodeHandle parameter parsing"
)
foreach(STRICT_RUNTIME_TOKEN
    resolveControllerRuntimeConfiguration
    ConflictWarningRegistry
    hasOnlyKeys
    kMaxPositionErrorHardCap
    kMaxOrientationErrorHardCap)
  require_contract_match("${RUNTIME_CONFIG_SOURCE}" "${STRICT_RUNTIME_TOKEN}"
    "strict runtime resolver token ${STRICT_RUNTIME_TOKEN}"
  )
endforeach()
require_contract_match("${CONTROLLER_SOURCE}"
  "resolveControllerRuntimeConfiguration"
  "Controller transactional strict runtime resolution"
)
require_contract_match("${CONTROL_CMAKE}"
  "src/controller_runtime_configuration[.]cpp"
  "strict runtime resolver source wiring"
)
require_contract_match("${CONTROL_CMAKE}"
  "catkin_add_gtest[ \t\r\n]*[(][ \t\r\n]*controller_runtime_configuration_test"
  "strict runtime resolver GTest target"
)
foreach(SAFETY_BOUND_TOKEN
    kMaxPositionErrorHardCap
    kMaxOrientationErrorHardCap
    "max_position_error_ > kMaxPositionErrorHardCap"
    "max_orientation_error_ > kMaxOrientationErrorHardCap")
  require_contract_match("${RUNTIME_SOURCE}" "${SAFETY_BOUND_TOKEN}"
    "immutable runtime safety bound ${SAFETY_BOUND_TOKEN}"
  )
endforeach()
string(FIND "${RUNTIME_SOURCE}" "void ControllerRuntime::publishStatus"
  PUBLISH_FUNCTION_OFFSET
)
if(PUBLISH_FUNCTION_OFFSET LESS 0)
  list(APPEND VIOLATIONS "missing ControllerRuntime publish functions")
else()
  string(SUBSTRING "${RUNTIME_SOURCE}" ${PUBLISH_FUNCTION_OFFSET} -1
    PUBLISH_FUNCTIONS
  )
  forbid_contract_match("${PUBLISH_FUNCTIONS}"
    "(controller_type|compliance_frame|error_frame|control_frame_source|controller_profile_name)[ \t\r\n]*="
    "identity assignment in publishStatus/publishDiagnostics"
  )
endif()

foreach(MESSAGE_CONTENT STATUS_MESSAGE DIAGNOSTICS_MESSAGE)
  require_contract_match("${${MESSAGE_CONTENT}}"
    "uint8 CONTROLLER_TYPE_CLASSICAL_IMPEDANCE=0"
    "${MESSAGE_CONTENT} controller-type constants"
  )
  require_contract_match("${${MESSAGE_CONTENT}}"
    "uint8 COMPLIANCE_FRAME_BASE=0"
    "${MESSAGE_CONTENT} compliance-frame constants"
  )
  require_contract_match("${${MESSAGE_CONTENT}}"
    "uint8 ERROR_FRAME_BASE=0"
    "${MESSAGE_CONTENT} error-frame constants"
  )
  require_contract_match("${${MESSAGE_CONTENT}}"
    "uint8 CONTROL_FRAME_SOURCE_CODE_DEFAULT=0"
    "${MESSAGE_CONTENT} config-source constants"
  )
  foreach(FIELD controller_type compliance_frame error_frame
                control_frame_source controller_profile_name)
    require_contract_match("${${MESSAGE_CONTENT}}" "[ \t\r\n]${FIELD}([ \t\r\n]|$)"
      "${MESSAGE_CONTENT} field ${FIELD}"
    )
  endforeach()
endforeach()

require_contract_match("${CONTROL_LAUNCH}"
  "<arg name=\"controller_profile\" default=\"se3_default\"[ \t]*/>"
  "controller_profile launch arg"
)
require_contract_match("${CONTROL_LAUNCH}"
  "<arg name=\"control_frame\" default=\"\"[ \t]*/>"
  "empty control_frame launch arg"
)
require_contract_match("${CONTROL_LAUNCH}"
  "<arg name=\"controller_config_ns\"[ \\t\\r\\n]+value=\"[$][(]eval[^\"]*/controllers/[^\"]*validated_controller_profile"
  "validated absolute controller-profile namespace"
)
require_contract_match("${CONTROL_LAUNCH}"
  "<arg name=\"advanced_config_ns\"[ \\t\\r\\n]+value=\"[$][(]eval[^\"]*/advanced/controller_numerics"
  "validated absolute advanced-controller namespace"
)
require_contract_match("${CONTROL_LAUNCH}"
  "/space_assembly/overrides/space_assembly_controller/control_frame"
  "absolute control-frame override key"
)
require_contract_match("${CONTROL_LAUNCH}"
  "type=\"str\""
  "explicit string type for the possibly-empty override"
)
require_contract_match("${CONTROL_LAUNCH}"
  "<arg name=\"impedance_config\" default=\"\"[ \t]*/>"
  "empty-by-default explicit legacy impedance arg"
)
require_contract_match("${CONTROL_LAUNCH}"
  "/space_assembly/legacy/impedance_config"
  "isolated explicit legacy impedance namespace"
)

require_contract_match("${CLASSICAL_PROFILE}" "algorithm:[ \t]*classical"
  "classical profile algorithm"
)
require_contract_match("${CLASSICAL_PROFILE}"
  "profile_name:[ \t]*classical_default"
  "classical profile identity"
)
require_contract_match("${CLASSICAL_PROFILE}"
  "stiffness:[ \t]*\\[2000\\.0, 2000\\.0, 300\\.0, 100\\.0, 100\\.0, 100\\.0\\]"
  "tested classical stiffness"
)
require_contract_match("${CLASSICAL_PROFILE}"
  "damping:[ \t]*\\[100\\.0, 100\\.0, 100\\.0, 20\\.0, 20\\.0, 20\\.0\\]"
  "tested classical damping"
)
require_contract_match("${CLASSICAL_PROFILE}" "control_frame:[ \t]*base"
  "classical profile base frame"
)
forbid_contract_match("${CLASSICAL_PROFILE}" "apparent_inertia"
  "classical apparent inertia"
)
require_contract_match("${SE3_PROFILE}" "algorithm:[ \t]*se3"
  "SE(3) profile algorithm"
)
require_contract_match("${SE3_PROFILE}" "profile_name:[ \t]*se3_default"
  "SE(3) profile identity"
)
require_contract_match("${SE3_PROFILE}"
  "stiffness:[ \t]*\\[2000\\.0, 2000\\.0, 2000\\.0, 500\\.0, 500\\.0, 500\\.0\\]"
  "tested SE(3) stiffness"
)
require_contract_match("${SE3_PROFILE}"
  "damping:[ \t]*\\[100\\.0, 100\\.0, 100\\.0, 50\\.0, 50\\.0, 50\\.0\\]"
  "tested SE(3) damping"
)
require_contract_match("${SE3_PROFILE}" "control_frame:[ \t]*tool"
  "SE(3) profile tool frame"
)
require_contract_match("${SE3_PROFILE}" "apparent_inertia"
  "SE(3) apparent inertia"
)
foreach(PROFILE_CONTENT CLASSICAL_PROFILE SE3_PROFILE)
  require_contract_match("${${PROFILE_CONTENT}}" "schema_version:[ \t]*1"
    "${PROFILE_CONTENT} schema version"
  )
  require_contract_match("${${PROFILE_CONTENT}}"
    "nullspace:[ \t\r\n]+[ \t]+stiffness:[ \t]*1\\.0[ \t\r\n]+[ \t]+damping:[ \t]*0\\.5"
    "${PROFILE_CONTENT} tested nullspace gains"
  )
endforeach()

string(REGEX MATCHALL "load_control_profiles[.]launch" SELECTED_PROFILE_LOADS
  "${CONTROL_LAUNCH}")
list(LENGTH SELECTED_PROFILE_LOADS SELECTED_PROFILE_LOAD_COUNT)
if(NOT SELECTED_PROFILE_LOAD_COUNT EQUAL 1)
  list(APPEND VIOLATIONS
    "expected exactly one canonical control-profile loader, found ${SELECTED_PROFILE_LOAD_COUNT}"
  )
endif()
forbid_contract_match("${CONTROL_LAUNCH}" "config/controllers/"
  "direct controller-profile file loading outside canonical loader"
)

string(REGEX MATCHALL "<class[ \t\r\n]" PLUGIN_CLASSES "${PLUGIN_XML}")
list(LENGTH PLUGIN_CLASSES PLUGIN_CLASS_COUNT)
if(NOT PLUGIN_CLASS_COUNT EQUAL 1)
  list(APPEND VIOLATIONS
    "expected exactly one exported controller plugin, found ${PLUGIN_CLASS_COUNT}"
  )
endif()
require_contract_match("${PLUGIN_XML}"
  "name=\"space_assembly_control/Controller\""
  "fixed controller plugin name"
)

if(VIOLATIONS)
  list(JOIN VIOLATIONS "\n  - " VIOLATION_TEXT)
  message(FATAL_ERROR
    "Controller startup/identity contract violations:\n  - ${VIOLATION_TEXT}"
  )
endif()

message(STATUS "Controller startup/identity contract passed")
