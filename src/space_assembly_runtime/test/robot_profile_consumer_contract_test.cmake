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

macro(require_single_robot_profile_load SOURCE_VARIABLE CONSUMER_NAME)
  foreach(REQUIRED_TOKEN
      robot_config_ns
      validateAbsoluteRobotConfigNamespace
      loadRobotKinematicsProfile)
    require_contract_match("${${SOURCE_VARIABLE}}" "${REQUIRED_TOKEN}"
      "${CONSUMER_NAME} startup token ${REQUIRED_TOKEN}"
    )
  endforeach()

  string(REGEX MATCHALL "loadRobotKinematicsProfile[ \\t\\r\\n]*[(]"
    PROFILE_LOADS "${${SOURCE_VARIABLE}}")
  list(LENGTH PROFILE_LOADS PROFILE_LOAD_COUNT)
  if(NOT PROFILE_LOAD_COUNT EQUAL 1)
    list(APPEND VIOLATIONS
      "expected exactly one ${CONSUMER_NAME} robot-profile load, found ${PROFILE_LOAD_COUNT}"
    )
  endif()

  forbid_contract_match("${${SOURCE_VARIABLE}}"
    "readTcpFrameParameters[ \\t\\r\\n]*[(]"
    "${CONSUMER_NAME} deprecated TCP parameter reader"
  )
endmacro()

read_contract_file(BUILDER_HEADER
  "${SOURCE_ROOT}/include/space_assembly_runtime/trajectory/cartesian_trajectory_builder.h"
  "CartesianTrajectoryBuilder header"
)
read_contract_file(BUILDER_SOURCE
  "${SOURCE_ROOT}/src/trajectory/cartesian_trajectory_builder.cpp"
  "CartesianTrajectoryBuilder source"
)
read_contract_file(PLANNER_SOURCE
  "${SOURCE_ROOT}/src/nodes/cartesian_planner.cpp"
  "Cartesian planner source"
)
read_contract_file(COMMAND_SENDER_SOURCE
  "${SOURCE_ROOT}/src/nodes/planner_command_sender.cpp"
  "planner command sender source"
)
read_contract_file(CONTACT_DETECTOR_SOURCE
  "${SOURCE_ROOT}/src/nodes/contact_detector.cpp"
  "contact detector source"
)
read_contract_file(WATCHDOG_SOURCE
  "${SOURCE_ROOT}/src/nodes/controller_watchdog.cpp"
  "controller watchdog source"
)
read_contract_file(RESET_HOME_SOURCE
  "${SOURCE_ROOT}/src/tools/reset_home.cpp"
  "reset_home source"
)
read_contract_file(CALIBRATOR_SOURCE
  "${SOURCE_ROOT}/src/tools/ft_sensor_joint_pose_calibrator.cpp"
  "FT sensor joint-pose calibrator source"
)
read_contract_file(SET_LOAD_SOURCE
  "${SOURCE_ROOT}/src/tools/set_franka_load.cpp"
  "set_franka_load source"
)
read_contract_file(EXPERIMENT_RECORDER_SOURCE
  "${SOURCE_ROOT}/src/nodes/experiment_recorder.cpp"
  "experiment recorder source"
)
read_contract_file(TRACKING_RECORDER_SOURCE
  "${SOURCE_ROOT}/src/nodes/trajectory_tracking_recorder.cpp"
  "trajectory tracking recorder source"
)
read_contract_file(STATIC_TF_SOURCE
  "${SOURCE_ROOT}/src/nodes/robot_profile_static_tf_publisher.cpp"
  "robot-profile static-TF publisher source"
)
read_contract_file(RUNTIME_CMAKE
  "${SOURCE_ROOT}/CMakeLists.txt"
  "runtime CMakeLists"
)
read_contract_file(RUNTIME_PACKAGE
  "${SOURCE_ROOT}/package.xml"
  "runtime package manifest"
)
read_contract_file(FRANKA_CONFIG_TEST
  "${SOURCE_ROOT}/test/franka_bringup_config_test.cpp"
  "Franka bringup pure-parser GTest"
)
read_contract_file(FRANKA_CONFIG_HEADER
  "${SOURCE_ROOT}/include/space_assembly_runtime/franka_bringup_config.h"
  "Franka bringup config header"
)
read_contract_file(FRANKA_CONFIG_SOURCE
  "${SOURCE_ROOT}/src/bringup/franka_bringup_config.cpp"
  "Franka bringup config source"
)

# Public business interfaces are derived once from one private namespace. Robot
# state remains a local ROS name so deployment remapping is the sole binding.
foreach(INTERFACE_SOURCE_VARIABLE
    PLANNER_SOURCE
    COMMAND_SENDER_SOURCE
    CONTACT_DETECTOR_SOURCE
    EXPERIMENT_RECORDER_SOURCE
    TRACKING_RECORDER_SOURCE
    WATCHDOG_SOURCE
    CALIBRATOR_SOURCE)
  require_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
    "space_assembly_common/interface_names[.]h"
    "${INTERFACE_SOURCE_VARIABLE} interface-name include"
  )
  require_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
    "interface_namespace"
    "${INTERFACE_SOURCE_VARIABLE} interface_namespace parameter"
  )
  require_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
    "makeInterfaceNames"
    "${INTERFACE_SOURCE_VARIABLE} canonical interface resolution"
  )
  require_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
    "public_node_handle"
    "${INTERFACE_SOURCE_VARIABLE} non-private business handle"
  )
  string(REGEX MATCHALL "makeInterfaceNames[ \t\r\n]*[(]"
    INTERFACE_RESOLVER_CALLS "${${INTERFACE_SOURCE_VARIABLE}}")
  list(LENGTH INTERFACE_RESOLVER_CALLS INTERFACE_RESOLVER_CALL_COUNT)
  if(NOT INTERFACE_RESOLVER_CALL_COUNT EQUAL 1)
    list(APPEND VIOLATIONS
      "expected exactly one ${INTERFACE_SOURCE_VARIABLE} interface resolution, found ${INTERFACE_RESOLVER_CALL_COUNT}"
    )
  endif()
  forbid_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
    "ros::NodeHandle[ \t]+topics_(nh|node)"
    "${INTERFACE_SOURCE_VARIABLE} private business-topic namespace"
  )
  foreach(FORBIDDEN_PRIVATE_TOPIC_KEY
      state command trajectory status error raw_wrench contact_wrench
      contact_state output status_topic)
    forbid_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
      "param[^;]*[\"]${FORBIDDEN_PRIVATE_TOPIC_KEY}[\"]"
      "${INTERFACE_SOURCE_VARIABLE} private ${FORBIDDEN_PRIVATE_TOPIC_KEY} topic key"
    )
  endforeach()
  forbid_contract_match("${${INTERFACE_SOURCE_VARIABLE}}"
    "[\"]/space_assembly/"
    "${INTERFACE_SOURCE_VARIABLE} hard-coded public interface"
  )
endforeach()

foreach(STATE_SOURCE_VARIABLE
    PLANNER_SOURCE EXPERIMENT_RECORDER_SOURCE TRACKING_RECORDER_SOURCE)
  require_contract_match("${${STATE_SOURCE_VARIABLE}}" "[\"]franka_states[\"]"
    "${STATE_SOURCE_VARIABLE} remappable local Franka-state subscription"
  )
  forbid_contract_match("${${STATE_SOURCE_VARIABLE}}"
    "/franka_state_controller/franka_states"
    "${STATE_SOURCE_VARIABLE} absolute Franka-state binding"
  )
endforeach()

foreach(REQUIRED_PLANNER_INTERFACE
    planner_command trajectory planner_status)
  require_contract_match("${PLANNER_SOURCE}"
    "interface_names_?[.]${REQUIRED_PLANNER_INTERFACE}"
    "cartesian planner ${REQUIRED_PLANNER_INTERFACE} interface"
  )
endforeach()
foreach(REQUIRED_SENDER_INTERFACE planner_command planner_status)
  require_contract_match("${COMMAND_SENDER_SOURCE}"
    "interface_names_?[.]${REQUIRED_SENDER_INTERFACE}"
    "planner command sender ${REQUIRED_SENDER_INTERFACE} interface"
  )
endforeach()
foreach(REQUIRED_CONTACT_INTERFACE contact_wrench contact_state)
  require_contract_match("${CONTACT_DETECTOR_SOURCE}"
    "interface_names_?[.]${REQUIRED_CONTACT_INTERFACE}"
    "contact detector ${REQUIRED_CONTACT_INTERFACE} interface"
  )
endforeach()
foreach(REQUIRED_RECORDER_INTERFACE trajectory contact_wrench contact_state)
  require_contract_match("${EXPERIMENT_RECORDER_SOURCE}"
    "interface_names_?[.]${REQUIRED_RECORDER_INTERFACE}"
    "experiment recorder ${REQUIRED_RECORDER_INTERFACE} interface"
  )
endforeach()
foreach(REQUIRED_TRACKING_INTERFACE trajectory trajectory_error)
  require_contract_match("${TRACKING_RECORDER_SOURCE}"
    "interface_names_?[.]${REQUIRED_TRACKING_INTERFACE}"
    "trajectory tracking recorder ${REQUIRED_TRACKING_INTERFACE} interface"
  )
endforeach()
require_contract_match("${EXPERIMENT_RECORDER_SOURCE}" "getTopic[ \t\r\n]*[(]"
  "experiment recorder resolved-topic metadata"
)
require_contract_match("${CALIBRATOR_SOURCE}" "interface_names_?[.]raw_wrench"
  "joint-pose calibrator raw-wrench interface"
)
foreach(FORBIDDEN_CALIBRATOR_TOPIC state_topic output_topic topics_nh)
  forbid_contract_match("${CALIBRATOR_SOURCE}" "${FORBIDDEN_CALIBRATOR_TOPIC}"
    "joint-pose calibrator obsolete ${FORBIDDEN_CALIBRATOR_TOPIC} metadata"
  )
endforeach()

foreach(MANAGER_SOURCE_VARIABLE COMMAND_SENDER_SOURCE WATCHDOG_SOURCE)
  foreach(REQUIRED_MANAGER_TOKEN
      controller_name
      controller_manager_ns
      validateAbsoluteRobotConfigNamespace
      ros::names::append)
    require_contract_match("${${MANAGER_SOURCE_VARIABLE}}" "${REQUIRED_MANAGER_TOKEN}"
      "${MANAGER_SOURCE_VARIABLE} manager token ${REQUIRED_MANAGER_TOKEN}"
    )
  endforeach()
  forbid_contract_match("${${MANAGER_SOURCE_VARIABLE}}"
    "controller_manager_ns_[ \t\r\n]*[+]"
    "${MANAGER_SOURCE_VARIABLE} manager service concatenation"
  )
endforeach()
require_contract_match("${WATCHDOG_SOURCE}" "controller_status"
  "controller watchdog canonical status interface"
)
forbid_contract_match("${WATCHDOG_SOURCE}" "status_topic"
  "controller watchdog private status-topic override"
)

# The builder receives a canonical base frame from its caller. It must neither
# invent a robot-specific default nor retain an unused second TCP-frame source.
require_contract_match("${BUILDER_HEADER}"
  "std::string[ \\t]+base_frame_id[ \\t]*;"
  "builder base_frame_id without a robot-specific default"
)
forbid_contract_match("${BUILDER_HEADER}" "panda_link0"
  "builder panda-specific base-frame default"
)
forbid_contract_match("${BUILDER_HEADER};${BUILDER_SOURCE}" "tcp_frame_id"
  "builder TCP frame field"
)
require_contract_match("${BUILDER_SOURCE}"
  "config_[.]base_frame_id[.]empty[ \\t\\r\\n]*[(]"
  "builder rejection of an empty base_frame_id"
)

require_single_robot_profile_load(PLANNER_SOURCE "cartesian_planner")
require_single_robot_profile_load(RESET_HOME_SOURCE "reset_home")
require_single_robot_profile_load(EXPERIMENT_RECORDER_SOURCE
  "experiment_recorder")
require_single_robot_profile_load(TRACKING_RECORDER_SOURCE
  "trajectory_tracking_recorder")

foreach(REQUIRED_TOKEN
    robot_config_ns
    validateAbsoluteRobotConfigNamespace
    loadFrankaLoadConfig)
  require_contract_match("${SET_LOAD_SOURCE}" "${REQUIRED_TOKEN}"
    "set_franka_load startup token ${REQUIRED_TOKEN}"
  )
endforeach()
forbid_contract_match("${SET_LOAD_SOURCE}"
  "ros::NodeHandle[ \\t]+load_nh"
  "set_franka_load legacy private load namespace"
)
foreach(REQUIRED_PAYLOAD_API_TOKEN
    FrankaLoadServicePayload
    makeFrankaLoadServicePayload)
  require_contract_match("${FRANKA_CONFIG_HEADER}"
    "${REQUIRED_PAYLOAD_API_TOKEN}"
    "Franka service-payload API token ${REQUIRED_PAYLOAD_API_TOKEN}"
  )
  require_contract_match("${FRANKA_CONFIG_SOURCE}"
    "${REQUIRED_PAYLOAD_API_TOKEN}"
    "Franka service-payload implementation token ${REQUIRED_PAYLOAD_API_TOKEN}"
  )
endforeach()
forbid_contract_match("${FRANKA_CONFIG_HEADER}" "franka_msgs"
  "franka_msgs dependency in pure Franka bringup API"
)
require_contract_match("${SET_LOAD_SOURCE}" "makeFrankaLoadServicePayload"
  "set_franka_load service-payload helper use"
)
require_contract_match("${SET_LOAD_SOURCE}"
  "request[.]request[.]mass[ \\t]*=[ \\t]*load_payload[.]mass"
  "set_franka_load mass assignment from pure payload"
)
require_contract_match("${SET_LOAD_SOURCE}"
  "request[.]request[.]F_x_center_load[^=]*=[ \\t\\r\\n]*load_payload[.]center_of_mass"
  "set_franka_load COM assignment from pure payload"
)
require_contract_match("${SET_LOAD_SOURCE}"
  "request[.]request[.]load_inertia[^=]*=[ \\t\\r\\n]*load_payload[.]inertia_column_major"
  "set_franka_load inertia assignment from pure payload"
)
forbid_contract_match("${FRANKA_CONFIG_TEST}" "ros/node_handle[.]h"
  "ROS NodeHandle include in pure Franka load GTest"
)
forbid_contract_match("${FRANKA_CONFIG_TEST}" "ros::NodeHandle"
  "ROS NodeHandle use in pure Franka load GTest"
)

foreach(REQUIRED_TOKEN
    robot_config_ns
    validateAbsoluteRobotConfigNamespace
    loadFtSensorMountProfile)
  require_contract_match("${CALIBRATOR_SOURCE}" "${REQUIRED_TOKEN}"
    "ft_sensor_joint_pose_calibrator startup token ${REQUIRED_TOKEN}"
  )
endforeach()
forbid_contract_match("${CALIBRATOR_SOURCE}"
  "loadRobotKinematicsProfile[ \\t\\r\\n]*[(]"
  "joint-pose calibrator second robot-profile snapshot"
)
forbid_contract_match("${CALIBRATOR_SOURCE}"
  "ros::NodeHandle[ \\t]+(sensor_nh|gravity_nh)"
  "joint-pose calibrator legacy physical namespace"
)

# Every value below must be consumed from the typed profile, rather than read
# again from legacy frames/tcp/motion namespaces.
require_contract_match("${PLANNER_SOURCE}"
  "robot_profile_?[.]base_frame_id"
  "planner base frame from typed robot profile"
)
require_contract_match("${PLANNER_SOURCE}"
  "robot_profile_?[.]tcp[.]transform_ee_tcp"
  "planner TCP transform from typed robot profile"
)
require_contract_match("${RESET_HOME_SOURCE}"
  "robot_profile_?[.]home_joint_position"
  "reset_home target from typed robot profile"
)
require_contract_match("${CALIBRATOR_SOURCE}"
  "mount_profile[.]robot[.]tcp[.]transform_ee_tcp"
  "calibrator TCP transform from typed robot profile"
)
require_contract_match("${CALIBRATOR_SOURCE}"
  "output_frame_id[ \\t\\r\\n]*=[ \\t\\r\\n]*mount_profile[.]robot[.]tcp[.]frame_id"
  "calibrator output frame from typed robot profile"
)
foreach(RECORDER_SOURCE_VARIABLE
    EXPERIMENT_RECORDER_SOURCE TRACKING_RECORDER_SOURCE)
  require_contract_match("${${RECORDER_SOURCE_VARIABLE}}"
    "robot_profile_?[.]base_frame_id"
    "${RECORDER_SOURCE_VARIABLE} base frame from typed robot profile"
  )
  require_contract_match("${${RECORDER_SOURCE_VARIABLE}}"
    "robot_profile_?[.]tcp[.]transform_ee_tcp"
    "${RECORDER_SOURCE_VARIABLE} TCP transform from typed robot profile"
  )
endforeach()

# Exactly one runtime node owns the canonical E -> TCP static transform. The
# source and production dependency/target wiring intentionally enter RED
# before the publisher implementation is added.
foreach(REQUIRED_STATIC_TF_TOKEN
    robot_config_ns
    validateAbsoluteRobotConfigNamespace
    loadRobotKinematicsProfile
    tf2_ros::StaticTransformBroadcaster
    geometry_msgs::TransformStamped
    sendTransform)
  require_contract_match("${STATIC_TF_SOURCE}" "${REQUIRED_STATIC_TF_TOKEN}"
    "static-TF publisher token ${REQUIRED_STATIC_TF_TOKEN}"
  )
endforeach()
string(REGEX MATCHALL "loadRobotKinematicsProfile[ \\t\\r\\n]*[(]"
  STATIC_TF_PROFILE_LOADS "${STATIC_TF_SOURCE}")
list(LENGTH STATIC_TF_PROFILE_LOADS STATIC_TF_PROFILE_LOAD_COUNT)
if(NOT STATIC_TF_PROFILE_LOAD_COUNT EQUAL 1)
  list(APPEND VIOLATIONS
    "expected exactly one static-TF publisher robot-profile load, found ${STATIC_TF_PROFILE_LOAD_COUNT}"
  )
endif()
require_contract_match("${STATIC_TF_SOURCE}"
  "robot_profile[.]ee_frame_id"
  "static-TF parent frame from typed robot profile"
)
require_contract_match("${STATIC_TF_SOURCE}"
  "robot_profile[.]tcp[.]frame_id"
  "static-TF child frame from typed robot profile"
)
require_contract_match("${STATIC_TF_SOURCE}"
  "robot_profile[.]tcp[.]transform_ee_tcp"
  "static-TF transform from typed robot profile"
)
require_contract_match("${RUNTIME_CMAKE}"
  "add_executable[ \\t\\r\\n]*[(][ \\t\\r\\n]*robot_profile_static_tf_publisher"
  "robot_profile_static_tf_publisher executable target"
)
require_contract_match("${RUNTIME_CMAKE}"
  "src/nodes/robot_profile_static_tf_publisher[.]cpp"
  "robot_profile_static_tf_publisher target source"
)
require_contract_match("${RUNTIME_CMAKE}" "tf2_ros"
  "runtime CMake tf2_ros dependency"
)
require_contract_match("${RUNTIME_PACKAGE}"
  "<depend>tf2_ros</depend>"
  "runtime package tf2_ros dependency"
)
require_contract_match("${RUNTIME_CMAKE}"
  "add_library[ \\t\\r\\n]*[(][ \\t\\r\\n]*space_assembly_runtime_bringup"
  "runtime bringup config library target"
)
require_contract_match("${RUNTIME_CMAKE}"
  "src/bringup/franka_bringup_config[.]cpp"
  "Franka bringup config source wiring"
)
require_contract_match("${RUNTIME_CMAKE}" "xmlrpcpp"
  "runtime xmlrpcpp CMake dependency"
)
require_contract_match("${RUNTIME_PACKAGE}" "<depend>xmlrpcpp</depend>"
  "runtime xmlrpcpp package dependency"
)
require_contract_match("${RUNTIME_PACKAGE}" "<build_depend>eigen</build_depend>"
  "runtime Eigen build dependency"
)

forbid_contract_match("${PLANNER_SOURCE}"
  "frames_node[.]param[^;]*base_frame_id"
  "planner frames/base_frame_id parameter read"
)
forbid_contract_match("${RESET_HOME_SOURCE}"
  "motion_nh[.]getParam[^;]*home_joint_position"
  "reset_home motion/home_joint_position parameter read"
)
forbid_contract_match("${CALIBRATOR_SOURCE}"
  "frames_nh[.]param[^;]*output_frame_id"
  "calibrator frames/output_frame_id parameter read"
)
foreach(RECORDER_SOURCE_VARIABLE
    EXPERIMENT_RECORDER_SOURCE TRACKING_RECORDER_SOURCE)
  forbid_contract_match("${${RECORDER_SOURCE_VARIABLE}}"
    "frames_nh[.]param[^;]*base_frame_id"
    "${RECORDER_SOURCE_VARIABLE} frames/base_frame_id parameter read"
  )
endforeach()

if(VIOLATIONS)
  list(JOIN VIOLATIONS "\n  - " VIOLATION_TEXT)
  message(FATAL_ERROR
    "Runtime robot-profile consumer contract violations:\n  - ${VIOLATION_TEXT}"
  )
endif()

message(STATUS "Runtime robot-profile consumer contract passed")
