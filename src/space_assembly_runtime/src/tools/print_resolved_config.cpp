#include <array>
#include <cstdlib>
#include <iostream>
#include <string>
#include <utility>

#include <ros/ros.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include <space_assembly_common/config_resolution.h>
#include <space_assembly_common/interface_names.h>
#include <space_assembly_common/robot_profile.h>
#include <space_assembly_control/controller_profile.h>
#include <space_assembly_control/controller_runtime_configuration.h>
#include <space_assembly_control/controller_safety_configuration.h>
#include <space_assembly_sensor/ft_sensor_profile.h>

#include <space_assembly_runtime/collision_profile.h>
#include <space_assembly_runtime/resolved_config_summary.h>

namespace runtime = space_assembly_runtime;
namespace common = space_assembly_common;
namespace control = space_assembly_control;
namespace sensor = space_assembly_sensor;

namespace {

using XmlValue = XmlRpc::XmlRpcValue;

constexpr const char *kDefaultCollisionConfigNamespace =
    "/space_assembly/profiles/collision/panda_conservative_v1";
constexpr const char *kDefaultTrajectoryConfigNamespace =
    "/space_assembly/profiles/trajectories/default_profiles";
constexpr const char *kDefaultControllerOverrideNamespace =
    "/space_assembly/overrides/space_assembly_controller";
constexpr const char *kDefaultAdvancedConfigNamespace =
    "/space_assembly/profiles/advanced/controller_numerics";
constexpr const char *kDefaultTrajectoryOverrideNamespace =
    "/space_assembly/overrides/planner_command_sender";

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

bool loadNamespaceParameter(const ros::NodeHandle &private_nh,
                            const std::string &key,
                            const std::string &default_value,
                            std::string *output, std::string *detail) {
  std::string candidate;
  if (default_value.empty()) {
    if (!private_nh.getParam(key, candidate) || candidate.empty()) {
      return fail(detail, "private parameter ~" + key +
                              " is required and must be non-empty");
    }
  } else {
    private_nh.param<std::string>(key, candidate, default_value);
  }

  std::string namespace_detail;
  if (!common::validateAbsoluteRobotConfigNamespace(candidate,
                                                     &namespace_detail)) {
    return fail(detail, "private parameter ~" + key + ": " +
                            namespace_detail);
  }
  *output = std::move(candidate);
  return true;
}

bool loadOptionalNamespaceParameter(const ros::NodeHandle &private_nh,
                                    const std::string &key,
                                    std::string *output,
                                    std::string *detail) {
  std::string candidate;
  private_nh.param<std::string>(key, candidate, "");
  if (candidate.empty()) {
    output->clear();
    return true;
  }
  std::string namespace_detail;
  if (!common::validateAbsoluteRobotConfigNamespace(candidate,
                                                     &namespace_detail)) {
    return fail(detail, "private parameter ~" + key + ": " +
                            namespace_detail);
  }
  *output = std::move(candidate);
  return true;
}

bool loadOptionalRoot(const std::string &config_namespace, XmlValue *root,
                      const XmlValue **root_pointer, std::string *detail) {
  *root_pointer = nullptr;
  if (config_namespace.empty()) {
    return true;
  }
  if (!ros::NodeHandle(config_namespace).getParam("", *root)) {
    return fail(detail, "explicit configuration namespace root is missing: " +
                            config_namespace);
  }
  if (root->getType() != XmlValue::TypeStruct) {
    return fail(detail, "explicit configuration namespace must be a struct: " +
                            config_namespace);
  }
  *root_pointer = root;
  return true;
}

bool requireStruct(const XmlValue &value, const std::string &path,
                   std::string *detail) {
  return value.getType() == XmlValue::TypeStruct ||
         fail(detail, path + ": expected struct");
}

bool requireMember(const XmlValue &value, const std::string &key,
                   const std::string &path, std::string *detail) {
  return value.hasMember(key) ||
         fail(detail, path + "." + key + ": missing required key");
}

bool readString(const XmlValue &parent, const std::string &key,
                const std::string &path, std::string *output,
                std::string *detail) {
  if (!requireMember(parent, key, path, detail) ||
      parent[key].getType() != XmlValue::TypeString) {
    return fail(detail, path + "." + key + ": expected string");
  }
  const std::string candidate = static_cast<std::string>(parent[key]);
  if (candidate.empty()) {
    return fail(detail, path + "." + key + ": value must be non-empty");
  }
  *output = candidate;
  return true;
}

bool readOptionalString(const XmlValue &parent, const std::string &key,
                        const std::string &path, std::string *output,
                        bool *present, std::string *detail) {
  *present = false;
  if (!parent.hasMember(key)) {
    return true;
  }
  if (parent[key].getType() != XmlValue::TypeString) {
    return fail(detail, path + "." + key + ": expected string");
  }
  const std::string candidate = static_cast<std::string>(parent[key]);
  if (!candidate.empty()) {
    *output = candidate;
    *present = true;
  }
  return true;
}

bool requireSchemaVersionOne(const XmlValue &root, const std::string &path,
                             std::string *detail) {
  return requireMember(root, "schema_version", path, detail) &&
         (root["schema_version"].getType() == XmlValue::TypeInt &&
              static_cast<int>(root["schema_version"]) == 1
          ? true
          : fail(detail, path +
                             ".schema_version: expected exact integer 1"));
}

bool namespaceLeafMatches(const std::string &config_namespace,
                          const std::string &profile_id,
                          const std::string &path,
                          std::string *detail) {
  const std::string leaf =
      config_namespace.substr(config_namespace.find_last_of('/') + 1U);
  return leaf == profile_id ||
         fail(detail, path + ": namespace leaf does not match selected id");
}

bool loadControllerSummary(
    const ros::NodeHandle &controller_nh,
    const ros::NodeHandle &advanced_nh,
    const ros::NodeHandle &override_nh,
    const std::string &controller_namespace,
    const XmlValue &robot_root,
    const XmlValue *legacy_controller,
    const XmlValue *legacy_impedance,
    std::string *profile_id,
    std::string *algorithm,
    std::string *compliance_frame,
    std::array<double, 7> *absolute_torque_limits,
    std::array<double, 7> *torque_rate_limits,
    std::string *detail) {
  XmlValue controller_root;
  XmlValue advanced_root;
  XmlValue override_root;
  if (!controller_nh.getParam("", controller_root) ||
      !advanced_nh.getParam("", advanced_root)) {
    return fail(detail,
                "controller or advanced configuration namespace is missing");
  }
  const XmlValue *override_pointer =
      override_nh.getParam("", override_root) ? &override_root : nullptr;
  if (override_pointer != nullptr &&
      override_pointer->getType() != XmlValue::TypeStruct) {
    return fail(detail, "controller override namespace must be a struct");
  }

  control::ResolvedControllerConfiguration configuration;
  if (!control::parseControllerConfiguration(
          controller_root, advanced_root, override_pointer,
          &configuration, detail)) {
    return false;
  }
  if (legacy_impedance != nullptr &&
      !control::applyLegacyImpedanceConfiguration(
          *legacy_impedance, &configuration, detail)) {
    return false;
  }

  *profile_id = configuration.profile_name;
  if (!namespaceLeafMatches(controller_namespace, *profile_id,
                            "controller_config_ns", detail)) {
    return false;
  }
  switch (configuration.algorithm_profile.controller_type) {
  case control::ControllerType::kClassicalImpedance:
    *algorithm = "classical";
    break;
  case control::ControllerType::kSe3Impedance:
    *algorithm = "se3";
    break;
  default:
    return fail(detail, "resolved controller algorithm is invalid");
  }
  switch (configuration.compliance_frame) {
  case control::ComplianceFrame::kBase:
    *compliance_frame = "base";
    break;
  case control::ComplianceFrame::kTool:
    *compliance_frame = "tool";
    break;
  default:
    return fail(detail, "resolved controller compliance frame is invalid");
  }

  control::ResolvedControllerSafetyConfiguration safety;
  std::string safety_warning;
  if (!control::resolveControllerSafetyConfiguration(
          robot_root, legacy_controller, legacy_impedance, override_pointer,
          &safety, &safety_warning, detail)) {
    return false;
  }
  if (!safety_warning.empty()) {
    ROS_WARN_STREAM("print_resolved_config: " << safety_warning);
  }
  control::ResolvedControllerRuntimeConfiguration runtime_configuration;
  std::string runtime_warning;
  if (!control::resolveControllerRuntimeConfiguration(
          legacy_controller, legacy_impedance, override_pointer,
          &runtime_configuration, &runtime_warning, detail)) {
    return false;
  }
  if (!runtime_warning.empty()) {
    ROS_WARN_STREAM("print_resolved_config: " << runtime_warning);
  }
  for (std::size_t index = 0; index < absolute_torque_limits->size(); ++index) {
    (*absolute_torque_limits)[index] =
        safety.limits.absolute[static_cast<Eigen::Index>(index)];
    (*torque_rate_limits)[index] =
        safety.limits.rate[static_cast<Eigen::Index>(index)];
  }
  return true;
}

bool loadTrajectorySummary(const ros::NodeHandle &private_nh,
                           const ros::NodeHandle &trajectory_nh,
                           const std::string &trajectory_namespace,
                           const XmlValue *legacy_catalog,
                           const XmlValue *scalar_overrides,
                           std::string *profile_id, std::string *catalog_id,
                           std::string *detail) {
  XmlValue root;
  if (!trajectory_nh.getParam("", root) ||
      !requireStruct(root, "trajectory_catalog", detail) ||
      !requireSchemaVersionOne(root, "trajectory_catalog", detail) ||
      !readString(root, "catalog_name", "trajectory_catalog", catalog_id,
                  detail) ||
      !namespaceLeafMatches(trajectory_namespace, *catalog_id,
                            "trajectory_config_ns", detail)) {
    return false;
  }

  if (!requireMember(root, "planner", "trajectory_catalog", detail) ||
      !requireStruct(root["planner"], "trajectory_catalog.planner", detail) ||
      !readString(root["planner"], "default_profile",
                  "trajectory_catalog.planner", profile_id, detail)) {
    return false;
  }
  if (root.hasMember("command_sender")) {
    if (!requireStruct(root["command_sender"],
                       "trajectory_catalog.command_sender", detail)) {
      return false;
    }
    bool present = false;
    if (!readOptionalString(root["command_sender"], "trajectory_profile",
                            "trajectory_catalog.command_sender", profile_id,
                            &present, detail)) {
      return false;
    }
  }

  const XmlValue &selected_root =
      legacy_catalog == nullptr ? root : *legacy_catalog;
  if (legacy_catalog != nullptr) {
    if (!requireMember(selected_root, "planner", "legacy_trajectory_catalog",
                       detail) ||
        !requireStruct(selected_root["planner"],
                       "legacy_trajectory_catalog.planner", detail) ||
        !readString(selected_root["planner"], "default_profile",
                    "legacy_trajectory_catalog.planner", profile_id,
                    detail)) {
      return false;
    }
    if (selected_root.hasMember("command_sender")) {
      if (!requireStruct(selected_root["command_sender"],
                         "legacy_trajectory_catalog.command_sender",
                         detail)) {
        return false;
      }
      bool present = false;
      if (!readOptionalString(selected_root["command_sender"], "profile_name",
                              "legacy_trajectory_catalog.command_sender",
                              profile_id, &present, detail)) {
        return false;
      }
    }
  }

  if (scalar_overrides != nullptr) {
    std::string explicit_profile;
    std::string legacy_alias;
    bool has_explicit_profile = false;
    bool has_legacy_alias = false;
    if (!readOptionalString(*scalar_overrides, "trajectory_profile",
                            "trajectory_overrides", &explicit_profile,
                            &has_explicit_profile, detail) ||
        !readOptionalString(*scalar_overrides, "profile_name",
                            "trajectory_overrides", &legacy_alias,
                            &has_legacy_alias, detail)) {
      return false;
    }
    if (has_explicit_profile) {
      *profile_id = explicit_profile;
      if (has_legacy_alias && legacy_alias != explicit_profile) {
        ROS_WARN_STREAM(
            "print_resolved_config: ignored deprecated trajectory "
            "profile_name because trajectory_profile has higher precedence");
      }
    } else if (has_legacy_alias) {
      *profile_id = legacy_alias;
      ROS_WARN_STREAM(
          "print_resolved_config: trajectory profile_name is deprecated; "
          "use trajectory_profile");
    }
  }

  std::string private_profile;
  private_nh.param<std::string>("trajectory_profile", private_profile, "");
  if (!private_profile.empty()) {
    *profile_id = private_profile;
  }
  if (!requireMember(selected_root, "profiles", "trajectory_catalog",
                     detail) ||
      !requireStruct(selected_root["profiles"],
                     "trajectory_catalog.profiles",
                     detail) ||
      !selected_root["profiles"].hasMember(*profile_id) ||
      selected_root["profiles"][*profile_id].getType() !=
          XmlValue::TypeStruct) {
    return fail(detail, "trajectory_catalog.profiles." + *profile_id +
                            ": selected profile is missing or invalid");
  }
  return true;
}

std::string calibrationId(const sensor::FtSensorProfile &profile) {
  const std::string sensor_id =
      profile.calibration.sensor_id.empty()
          ? (profile.sensor_id.empty() ? profile.sensor_frame_id
                                       : profile.sensor_id)
          : profile.calibration.sensor_id;
  return sensor_id + "_v" +
         std::to_string(profile.calibration.calibration_version);
}

bool collectSummaryInput(const ros::NodeHandle &private_nh,
                         runtime::ResolvedConfigSummaryInput *input,
                         std::string *detail) {
  runtime::ResolvedConfigSummaryInput candidate;
  if (!loadNamespaceParameter(private_nh, "robot_config_ns", "",
                              &candidate.robot_config_namespace, detail) ||
      !loadNamespaceParameter(private_nh, "controller_config_ns", "",
                              &candidate.controller_config_namespace,
                              detail) ||
      !loadNamespaceParameter(
          private_nh, "collision_config_ns",
          kDefaultCollisionConfigNamespace,
          &candidate.collision_config_namespace, detail) ||
      !loadNamespaceParameter(
          private_nh, "trajectory_config_ns",
          kDefaultTrajectoryConfigNamespace,
          &candidate.trajectory_config_namespace, detail)) {
    return false;
  }

  std::string override_namespace;
  std::string advanced_namespace;
  std::string legacy_controller_namespace;
  std::string legacy_impedance_namespace;
  std::string legacy_planner_namespace;
  std::string trajectory_override_namespace;
  if (!loadNamespaceParameter(private_nh, "override_config_ns",
                              kDefaultControllerOverrideNamespace,
                              &override_namespace, detail) ||
      !loadNamespaceParameter(private_nh, "advanced_config_ns",
                              kDefaultAdvancedConfigNamespace,
                              &advanced_namespace, detail) ||
      !loadOptionalNamespaceParameter(
          private_nh, "legacy_controller_config_ns",
          &legacy_controller_namespace, detail) ||
      !loadOptionalNamespaceParameter(
          private_nh, "legacy_impedance_config_ns",
          &legacy_impedance_namespace, detail) ||
      !loadOptionalNamespaceParameter(private_nh, "legacy_planner_config_ns",
                                      &legacy_planner_namespace, detail) ||
      !loadNamespaceParameter(private_nh, "trajectory_override_ns",
                              kDefaultTrajectoryOverrideNamespace,
                              &trajectory_override_namespace, detail)) {
    return false;
  }

  XmlValue legacy_controller_root;
  XmlValue legacy_impedance_root;
  XmlValue legacy_planner_root;
  const XmlValue *legacy_controller_pointer = nullptr;
  const XmlValue *legacy_impedance_pointer = nullptr;
  const XmlValue *legacy_planner_pointer = nullptr;
  if (!loadOptionalRoot(legacy_controller_namespace, &legacy_controller_root,
                        &legacy_controller_pointer, detail) ||
      !loadOptionalRoot(legacy_impedance_namespace, &legacy_impedance_root,
                        &legacy_impedance_pointer, detail) ||
      !loadOptionalRoot(legacy_planner_namespace, &legacy_planner_root,
                        &legacy_planner_pointer, detail)) {
    return false;
  }

  XmlValue trajectory_override_root;
  const XmlValue *trajectory_override_pointer = nullptr;
  if (ros::NodeHandle(trajectory_override_namespace)
          .getParam("", trajectory_override_root)) {
    if (!requireStruct(trajectory_override_root, "trajectory_overrides",
                       detail)) {
      return false;
    }
    trajectory_override_pointer = &trajectory_override_root;
    if (trajectory_override_root.hasMember("command_sender")) {
      if (!requireStruct(trajectory_override_root["command_sender"],
                         "trajectory_overrides.command_sender", detail)) {
        return false;
      }
      trajectory_override_pointer =
          &trajectory_override_root["command_sender"];
    }
  }

  private_nh.param<std::string>("interface_namespace",
                                candidate.interface_namespace,
                                "/space_assembly");
  common::InterfaceNames interface_names;
  if (!common::makeInterfaceNames(candidate.interface_namespace,
                                  &interface_names, detail)) {
    return false;
  }
  if (candidate.interface_namespace.back() == '/') {
    candidate.interface_namespace.pop_back();
  }

  ros::NodeHandle robot_nh(candidate.robot_config_namespace);
  common::RobotKinematicsProfile robot_profile;
  if (!common::loadRobotKinematicsProfile(robot_nh, &robot_profile, detail)) {
    return false;
  }
  XmlValue robot_root;
  if (!robot_nh.getParam("", robot_root)) {
    return fail(detail, "robot profile namespace root is missing");
  }
  candidate.robot_profile_id = robot_profile.profile_name;
  candidate.tcp_frame_id = robot_profile.tcp.frame_id;
  for (Eigen::Index row = 0; row < 4; ++row) {
    for (Eigen::Index column = 0; column < 4; ++column) {
      candidate.tcp_transform[static_cast<std::size_t>(4 * row + column)] =
          robot_profile.tcp.transform_ee_tcp(row, column);
    }
  }
  candidate.hard_absolute_torque_limits = common::kAbsoluteTorqueHardCaps;
  candidate.hard_torque_rate_limits = common::kTorqueRateHardCaps;

  sensor::FtSensorProfile ft_profile;
  if (!sensor::loadFtSensorProfile(robot_nh, &ft_profile, detail)) {
    return false;
  }
  candidate.ft_calibration_id = calibrationId(ft_profile);
  candidate.ft_calibration_valid = ft_profile.calibration.valid;
  candidate.ft_calibration_approved = ft_profile.calibration.approved;
  candidate.ft_calibration_sample_count = ft_profile.calibration.sample_count;
  candidate.ft_force_rmse = ft_profile.calibration.force_rmse;
  candidate.ft_torque_rmse = ft_profile.calibration.torque_rmse;
  candidate.ft_condition_number = ft_profile.calibration.condition_number;

  if (!loadControllerSummary(
          ros::NodeHandle(candidate.controller_config_namespace),
          ros::NodeHandle(advanced_namespace),
          ros::NodeHandle(override_namespace),
          candidate.controller_config_namespace, robot_root,
          legacy_controller_pointer, legacy_impedance_pointer,
          &candidate.controller_profile_id,
          &candidate.controller_algorithm, &candidate.compliance_frame,
          &candidate.soft_absolute_torque_limits,
          &candidate.soft_torque_rate_limits,
          detail)) {
    return false;
  }

  XmlValue collision_root;
  if (!ros::NodeHandle(candidate.collision_config_namespace)
           .getParam("", collision_root)) {
    return fail(detail, "collision profile namespace root is missing");
  }
  runtime::CollisionProfile collision_profile;
  if (!runtime::parseCollisionProfile(collision_root, &collision_profile,
                                      detail)) {
    return false;
  }
  candidate.collision_profile_id = collision_profile.profile_id;
  candidate.collision_profile_version = collision_profile.profile_version;
  candidate.collision_profile_approved = collision_profile.approved;

  if (!loadTrajectorySummary(
          private_nh,
          ros::NodeHandle(candidate.trajectory_config_namespace),
          candidate.trajectory_config_namespace,
          legacy_planner_pointer,
          trajectory_override_pointer,
          &candidate.trajectory_profile_id,
          &candidate.trajectory_catalog_id, detail)) {
    return false;
  }

  *input = std::move(candidate);
  return true;
}

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "print_resolved_config");
  ros::NodeHandle private_nh("~");

  runtime::ResolvedConfigSummaryInput input;
  std::string detail;
  if (!collectSummaryInput(private_nh, &input, &detail)) {
    ROS_ERROR_STREAM("print_resolved_config: " << detail);
    return EXIT_FAILURE;
  }

  std::string summary;
  if (!runtime::buildResolvedConfigSummary(input, &summary, &detail)) {
    ROS_ERROR_STREAM("print_resolved_config: " << detail);
    return EXIT_FAILURE;
  }
  std::cout << summary << std::flush;
  return std::cout.good() ? EXIT_SUCCESS : EXIT_FAILURE;
}
