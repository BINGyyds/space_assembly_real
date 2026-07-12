cmake_minimum_required(VERSION 3.10)

if(DEFINED CALIBRATOR_SOURCE_FILE)
  set(CALIBRATOR_SOURCE "${CALIBRATOR_SOURCE_FILE}")
elseif(DEFINED SOURCE_ROOT)
  set(CALIBRATOR_SOURCE
    "${SOURCE_ROOT}/src/tools/ft_sensor_joint_pose_calibrator.cpp")
else()
  message(FATAL_ERROR
    "SOURCE_ROOT or CALIBRATOR_SOURCE_FILE is required")
endif()

if(NOT EXISTS "${CALIBRATOR_SOURCE}")
  message(FATAL_ERROR "calibrator source does not exist: ${CALIBRATOR_SOURCE}")
endif()

file(READ "${CALIBRATOR_SOURCE}" CALIBRATOR_TEXT)
string(REGEX MATCHALL
  "period[.]toSec[ \t\r\n]*[(][ \t\r\n]*[)]"
  CONTROL_PERIOD_ACCUMULATIONS
  "${CALIBRATOR_TEXT}"
)
list(LENGTH CONTROL_PERIOD_ACCUMULATIONS CONTROL_PERIOD_ACCUMULATION_COUNT)
if(NOT CONTROL_PERIOD_ACCUMULATION_COUNT EQUAL 1)
  message(FATAL_ERROR
    "the Franka control callback must read period.toSec() exactly once; "
    "found ${CONTROL_PERIOD_ACCUMULATION_COUNT}")
endif()
