set(TOOL_SOURCE
    "${SOURCE_ROOT}/src/tools/print_resolved_config.cpp")
set(RUNTIME_CMAKE "${SOURCE_ROOT}/CMakeLists.txt")

if(NOT EXISTS "${TOOL_SOURCE}")
  message(FATAL_ERROR "print_resolved_config source is missing")
endif()

file(READ "${TOOL_SOURCE}" TOOL_TEXT)
file(READ "${RUNTIME_CMAKE}" CMAKE_TEXT)

foreach(REQUIRED_MARKER
        "loadRobotKinematicsProfile"
        "loadFtSensorProfile"
        "parseCollisionProfile"
        "parseControllerConfiguration"
        "applyLegacyImpedanceConfiguration"
        "resolveControllerSafetyConfiguration"
        "resolveControllerRuntimeConfiguration"
        "kAbsoluteTorqueHardCaps"
        "kTorqueRateHardCaps"
        "legacy_controller_config_ns"
        "legacy_impedance_config_ns"
        "legacy_planner_config_ns"
        "trajectory_override_ns"
        "command_sender"
        "buildResolvedConfigSummary")
  if(NOT TOOL_TEXT MATCHES "${REQUIRED_MARKER}")
    message(FATAL_ERROR
            "print_resolved_config must use ${REQUIRED_MARKER}")
  endif()
endforeach()

foreach(FORBIDDEN_MARKER
        "force_bias"
        "torque_bias"
        "center_of_mass"
        "waypoints"
        "calibration.source"
        "calibration.detail")
  if(TOOL_TEXT MATCHES "${FORBIDDEN_MARKER}")
    message(FATAL_ERROR
            "print_resolved_config must not expose ${FORBIDDEN_MARKER}")
  endif()
endforeach()

if(NOT CMAKE_TEXT MATCHES
   "add_executable\\(print_resolved_config[ \t\r\n]+src/tools/print_resolved_config.cpp\\)")
  message(FATAL_ERROR "print_resolved_config executable is not registered")
endif()
if(NOT CMAKE_TEXT MATCHES "space_assembly_control")
  message(FATAL_ERROR
          "print_resolved_config must link the typed control resolvers")
endif()
if(NOT CMAKE_TEXT MATCHES
   "add_test\\(NAME print_resolved_config_contract_test")
  message(FATAL_ERROR "print_resolved_config contract test is not registered")
endif()
