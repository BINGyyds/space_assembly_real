cmake_minimum_required(VERSION 3.10)

if(NOT DEFINED SOURCE_ROOT)
  get_filename_component(TEST_DIRECTORY "${CMAKE_CURRENT_LIST_FILE}" DIRECTORY)
  get_filename_component(SOURCE_ROOT "${TEST_DIRECTORY}" DIRECTORY)
endif()
get_filename_component(SOURCE_ROOT "${SOURCE_ROOT}" ABSOLUTE)

set(RUNTIME_HEADER
  "${SOURCE_ROOT}/include/space_assembly_control/controller_runtime.h"
)
set(RUNTIME_SOURCE "${SOURCE_ROOT}/src/controller_runtime.cpp")
set(RUNTIME_CONFIG_SOURCE
  "${SOURCE_ROOT}/src/controller_runtime_configuration.cpp")
set(CONTROLLER_SOURCE "${SOURCE_ROOT}/src/controller.cpp")
set(BUILDER_SOURCE "${SOURCE_ROOT}/src/impedance_input_builder.cpp")
set(IMPEDANCE_HEADER
  "${SOURCE_ROOT}/include/space_assembly_control/impedance_algorithm.h"
)

set(CONTROL_BOUNDARY "")
foreach(SOURCE_FILE
    "${RUNTIME_HEADER}"
    "${RUNTIME_SOURCE}"
    "${RUNTIME_CONFIG_SOURCE}"
    "${CONTROLLER_SOURCE}"
    "${BUILDER_SOURCE}"
    "${IMPEDANCE_HEADER}")
  if(NOT EXISTS "${SOURCE_FILE}")
    message(FATAL_ERROR "Missing controller wrench boundary: ${SOURCE_FILE}")
  endif()
  file(READ "${SOURCE_FILE}" SOURCE_CONTENT)
  set(CONTROL_BOUNDARY "${CONTROL_BOUNDARY}\n${SOURCE_CONTENT}")
endforeach()

function(assert_boundary_does_not_match PATTERN DETAIL)
  if(CONTROL_BOUNDARY MATCHES "${PATTERN}")
    message(FATAL_ERROR "Forbidden controller wrench path (${DETAIL})")
  endif()
endfunction()

assert_boundary_does_not_match("WrenchStamped" "WrenchStamped dependency")
assert_boundary_does_not_match(
  "RealtimeBuffer[ \t\r\n]*<[^>]*[Ww]rench[^>]*>"
  "RealtimeBuffer instantiated with a wrench type"
)
assert_boundary_does_not_match(
  "[Ww]rench[A-Za-z0-9_]*[Bb]uffer|[Bb]uffer[A-Za-z0-9_]*[Ww]rench"
  "wrench-named buffer"
)
assert_boundary_does_not_match(
  "(measured|contact|external)_wrench_(callback|subscriber|buffer|scale|limit|timeout|topic|max_abs)"
  "measured/contact wrench callback, subscriber, buffer, scale, or limit"
)
assert_boundary_does_not_match(
  "([Mm]easured|[Cc]ontact|[Ee]xternal)[A-Za-z0-9_]*[Ww]rench[A-Za-z0-9_]*([Cc]allback|[Ss]ubscriber|[Bb]uffer|[Ss]cale|[Ll]imit)"
  "camel-case measured/contact wrench path"
)
assert_boundary_does_not_match(
  "([Cc]allback|[Ss]ubscriber|[Bb]uffer|[Ss]cale|[Ll]imit)[A-Za-z0-9_]*([Mm]easured|[Cc]ontact|[Ee]xternal)[A-Za-z0-9_]*[Ww]rench"
  "reverse-order measured/contact wrench path"
)

file(READ "${RUNTIME_SOURCE}" RUNTIME_SOURCE_CONTENT)
file(READ "${RUNTIME_CONFIG_SOURCE}" RUNTIME_CONFIG_SOURCE_CONTENT)
if(RUNTIME_SOURCE_CONTENT MATCHES "external_wrench_feedback")
  message(FATAL_ERROR
    "ControllerRuntime must consume typed configuration, not legacy external-wrench keys"
  )
endif()
foreach(REQUIRED_STRICT_TOKEN
    validateExternalFeedback
    external_wrench_feedback
    "expected boolean"
    "enabled=true is unsupported")
  if(NOT RUNTIME_CONFIG_SOURCE_CONTENT MATCHES "${REQUIRED_STRICT_TOKEN}")
    message(FATAL_ERROR
      "Strict runtime resolver is missing ${REQUIRED_STRICT_TOKEN}"
    )
  endif()
endforeach()
if(RUNTIME_CONFIG_SOURCE_CONTENT MATCHES
   "external_wrench_feedback[^;]*[.]param[ \t\r\n]*[(]")
  message(FATAL_ERROR
    "Legacy external-wrench switch must not use permissive NodeHandle::param"
  )
endif()
if(NOT RUNTIME_CONFIG_SOURCE_CONTENT MATCHES
    "return !enabled[^;]*fail[ \t\r\n]*[(]detail")
  message(FATAL_ERROR
    "Strict external_wrench_feedback enabled path must reject startup"
  )
endif()

file(READ "${CONTROLLER_SOURCE}" CONTROLLER_SOURCE_CONTENT)
string(REPLACE "\n" " " CONTROLLER_SOURCE_NORMALIZED
  "${CONTROLLER_SOURCE_CONTENT}"
)
string(REPLACE "\r" " " CONTROLLER_SOURCE_NORMALIZED
  "${CONTROLLER_SOURCE_NORMALIZED}"
)
string(REPLACE "\t" " " CONTROLLER_SOURCE_NORMALIZED
  "${CONTROLLER_SOURCE_NORMALIZED}"
)
string(REGEX MATCHALL
  "buildImpedanceInput[ \t\r\n]*\\("
  BUILDER_CALLS
  "${CONTROLLER_SOURCE_CONTENT}"
)
list(LENGTH BUILDER_CALLS BUILDER_CALL_COUNT)
if(NOT BUILDER_CALL_COUNT EQUAL 1)
  message(FATAL_ERROR
    "Controller must call buildImpedanceInput exactly once"
  )
endif()
if(CONTROLLER_SOURCE_CONTENT MATCHES
   "input\\.native_feedforward_wrench[ \t\r\n]*=")
  message(FATAL_ERROR
    "Controller must not bypass the compliance-frame input builder"
  )
endif()

file(READ "${BUILDER_SOURCE}" BUILDER_SOURCE_CONTENT)
string(REPLACE "\n" " " BUILDER_SOURCE_NORMALIZED
  "${BUILDER_SOURCE_CONTENT}"
)
string(REPLACE "\r" " " BUILDER_SOURCE_NORMALIZED
  "${BUILDER_SOURCE_NORMALIZED}"
)
string(REPLACE "\t" " " BUILDER_SOURCE_NORMALIZED
  "${BUILDER_SOURCE_NORMALIZED}"
)
string(REGEX MATCHALL
  "frame_input\\.feedforward_wrench_desired_tool[ \t\r\n]*="
  DESIRED_TOOL_BUILDER_ASSIGNMENTS
  "${BUILDER_SOURCE_CONTENT}"
)
list(LENGTH DESIRED_TOOL_BUILDER_ASSIGNMENTS
  DESIRED_TOOL_BUILDER_ASSIGNMENT_COUNT
)
if(NOT DESIRED_TOOL_BUILDER_ASSIGNMENT_COUNT EQUAL 1 OR
   NOT BUILDER_SOURCE_NORMALIZED MATCHES
     "frame_input\\.feedforward_wrench_desired_tool *= *reference\\.feedforward_wrench_desired_tool *;")
  message(FATAL_ERROR
    "Builder must map the desired-tool wrench into the adapter exactly once"
  )
endif()
string(REGEX MATCHALL
  "candidate\\.native_feedforward_wrench[ \t\r\n]*="
  NATIVE_BUILDER_ASSIGNMENTS
  "${BUILDER_SOURCE_CONTENT}"
)
list(LENGTH NATIVE_BUILDER_ASSIGNMENTS NATIVE_BUILDER_ASSIGNMENT_COUNT)
if(NOT NATIVE_BUILDER_ASSIGNMENT_COUNT EQUAL 1 OR
   NOT BUILDER_SOURCE_NORMALIZED MATCHES
     "candidate\\.native_feedforward_wrench *= *frame_output\\.native_feedforward_wrench *;")
  message(FATAL_ERROR
    "Builder must publish only the adapter-native feedforward wrench"
  )
endif()
if(BUILDER_SOURCE_CONTENT MATCHES
   "jacobian[ \t\r\n]*\\.transpose|body_jacobian[ \t\r\n]*\\.transpose")
  message(FATAL_ERROR
    "Builder must not apply the algorithm's J^T wrench mapping"
  )
endif()

file(READ "${IMPEDANCE_HEADER}" IMPEDANCE_HEADER_CONTENT)
if(NOT IMPEDANCE_HEADER_CONTENT MATCHES
    "math::Vector6d native_feedforward_wrench[ \t\r\n]*=[ \t\r\n]*math::Vector6d::Zero\\(\\);"
  )
  message(FATAL_ERROR
    "ImpedanceInput must expose only native_feedforward_wrench at the algorithm boundary"
  )
endif()

message(STATUS "Controller measured-wrench isolation contract passed")
