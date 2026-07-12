#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <utility>

#include <franka_msgs/SetFullCollisionBehavior.h>
#include <franka_msgs/SetLoad.h>
#include <ros/ros.h>
#include <space_assembly_common/config_resolution.h>
#include <space_assembly_common/interface_names.h>
#include <space_assembly_common/robot_profile.h>
#include <space_assembly_msgs/HardwareSafetyStatus.h>
#include <space_assembly_runtime/collision_profile.h>
#include <space_assembly_runtime/franka_bringup_config.h>

namespace {

constexpr const char *kSetLoadService = "/franka_control/set_load";

bool waitForService(const std::string &service_name, double wait_timeout) {
  ROS_INFO_STREAM("set_franka_load: waiting for service `" << service_name
                                                            << "`");
  if (!ros::service::waitForService(service_name,
                                    ros::Duration(wait_timeout))) {
    ROS_FATAL_STREAM("set_franka_load: service `" << service_name
                                                   << "` is not available");
    return false;
  }
  return true;
}

bool namespaceSelectsRobotProfile(
    const std::string &robot_config_ns,
    const space_assembly_common::RobotKinematicsProfile &profile,
    std::string *detail) {
  const std::size_t separator = robot_config_ns.find_last_of('/');
  const std::string selected_name = robot_config_ns.substr(separator + 1U);
  if (selected_name != profile.profile_name) {
    if (detail != nullptr) {
      *detail = "robot profile namespace leaf `" + selected_name +
                "` does not match profile_name `" + profile.profile_name +
                "`";
    }
    return false;
  }
  return true;
}

bool namespaceSelectsCollisionProfile(
    const std::string &collision_config_ns,
    const space_assembly_runtime::CollisionProfile &profile,
    std::string *detail) {
  const std::size_t separator = collision_config_ns.find_last_of('/');
  const std::string selected_name =
      collision_config_ns.substr(separator + 1U);
  const std::string expected_name =
      profile.profile_id + "_v" + std::to_string(profile.profile_version);
  if (selected_name != expected_name) {
    if (detail != nullptr) {
      *detail = "collision profile namespace leaf `" + selected_name +
                "` does not match identity `" + expected_name + "`";
    }
    return false;
  }
  return true;
}

bool validateLegacyFrankaLoadConfig(const XmlRpc::XmlRpcValue &legacy,
                                    std::string *detail) {
  using XmlValue = XmlRpc::XmlRpcValue;
  if (legacy.getType() != XmlValue::TypeStruct) {
    if (detail != nullptr) {
      *detail = "legacy Franka-load config must be a struct";
    }
    return false;
  }
  space_assembly_common::LegacySafetyConfig safety;
  if (legacy.hasMember("collision_behavior")) {
    const XmlValue &collision = legacy["collision_behavior"];
    if (collision.getType() != XmlValue::TypeStruct) {
      if (detail != nullptr) {
        *detail = "legacy collision_behavior must be a struct";
      }
      return false;
    }
    if (collision.hasMember("configure")) {
      if (collision["configure"].getType() != XmlValue::TypeBoolean) {
        if (detail != nullptr) {
          *detail = "legacy collision_behavior.configure must be boolean";
        }
        return false;
      }
      safety.collision_configure =
          static_cast<bool>(collision["configure"]);
    }
    for (const char *key : {"torque_threshold", "force_threshold"}) {
      if (!collision.hasMember(key)) {
        continue;
      }
      double threshold = 0.0;
      if (collision[key].getType() == XmlValue::TypeInt) {
        threshold = static_cast<int>(collision[key]);
      } else if (collision[key].getType() == XmlValue::TypeDouble) {
        threshold = static_cast<double>(collision[key]);
      } else {
        if (detail != nullptr) {
          *detail = std::string("legacy collision_behavior.") + key +
                    " must be numeric";
        }
        return false;
      }
      if (!std::isfinite(threshold) || threshold <= 0.0) {
        if (detail != nullptr) {
          *detail = std::string("legacy collision_behavior.") + key +
                    " must be finite and positive";
        }
        return false;
      }
      if (std::string(key) == "torque_threshold") {
        safety.collision_torque_threshold = threshold;
      } else {
        safety.collision_force_threshold = threshold;
      }
    }
  }
  space_assembly_common::LegacySafetyResolution resolution;
  if (!space_assembly_common::resolveLegacySafetyConfig(
          safety, &resolution, detail)) {
    return false;
  }
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

template <typename Source, typename Destination>
void copyArray(const Source &source, Destination *destination) {
  std::copy(source.begin(), source.end(), destination->begin());
}

bool applyFrankaLoad(
    ros::NodeHandle &node_handle,
    const space_assembly_runtime::FrankaLoadConfig &config,
    double wait_timeout) {
  if (!waitForService(kSetLoadService, wait_timeout)) {
    return false;
  }

  const space_assembly_runtime::FrankaLoadServicePayload payload =
      space_assembly_runtime::makeFrankaLoadServicePayload(config);
  franka_msgs::SetLoad service;
  service.request.mass = payload.mass;
  copyArray(payload.center_of_mass, &service.request.F_x_center_load);
  copyArray(payload.inertia_column_major, &service.request.load_inertia);

  ros::ServiceClient client =
      node_handle.serviceClient<franka_msgs::SetLoad>(kSetLoadService);
  if (!client.call(service)) {
    ROS_FATAL_STREAM("set_franka_load: transport failure calling `"
                     << kSetLoadService << "`");
    return false;
  }
  if (!service.response.success) {
    ROS_FATAL_STREAM("set_franka_load: set-load service rejected request: "
                     << service.response.error);
    return false;
  }
  ROS_INFO_STREAM("set_franka_load: applied mass=" << config.mass
                                                    << " kg, COM_EE=["
                                                    << config.center_of_mass_ee[0]
                                                    << ", "
                                                    << config.center_of_mass_ee[1]
                                                    << ", "
                                                    << config.center_of_mass_ee[2]
                                                    << "] m");
  return true;
}

bool applyCollisionProfile(
    ros::NodeHandle &node_handle,
    const space_assembly_runtime::CollisionProfile &profile) {
  if (!waitForService(profile.service.name, profile.service.wait_timeout)) {
    return false;
  }

  franka_msgs::SetFullCollisionBehavior service;
  copyArray(profile.lower_torque_acceleration,
            &service.request.lower_torque_thresholds_acceleration);
  copyArray(profile.upper_torque_acceleration,
            &service.request.upper_torque_thresholds_acceleration);
  copyArray(profile.lower_torque_nominal,
            &service.request.lower_torque_thresholds_nominal);
  copyArray(profile.upper_torque_nominal,
            &service.request.upper_torque_thresholds_nominal);
  copyArray(profile.lower_force_acceleration,
            &service.request.lower_force_thresholds_acceleration);
  copyArray(profile.upper_force_acceleration,
            &service.request.upper_force_thresholds_acceleration);
  copyArray(profile.lower_force_nominal,
            &service.request.lower_force_thresholds_nominal);
  copyArray(profile.upper_force_nominal,
            &service.request.upper_force_thresholds_nominal);

  ros::ServiceClient client =
      node_handle.serviceClient<franka_msgs::SetFullCollisionBehavior>(
          profile.service.name);
  if (!client.call(service)) {
    ROS_FATAL_STREAM("set_franka_load: transport failure calling `"
                     << profile.service.name << "`");
    return false;
  }
  if (!service.response.success) {
    ROS_FATAL_STREAM(
        "set_franka_load: collision service rejected approved profile: "
        << service.response.error);
    return false;
  }
  ROS_INFO_STREAM("set_franka_load: applied approved collision profile `"
                  << profile.profile_id << "` version "
                  << profile.profile_version);
  return true;
}

class HardwareSafetyStatusProvider {
 public:
  HardwareSafetyStatusProvider(std::string robot_profile_id,
                               std::string collision_profile_id,
                               std::int32_t collision_profile_version)
      : robot_profile_id_(std::move(robot_profile_id)),
        collision_profile_id_(std::move(collision_profile_id)),
        collision_profile_version_(collision_profile_version) {}

  bool handle(space_assembly_msgs::HardwareSafetyStatus::Request &,
              space_assembly_msgs::HardwareSafetyStatus::Response &response) {
    response.ready = true;
    response.robot_profile_id = robot_profile_id_;
    response.collision_profile_id = collision_profile_id_;
    response.collision_profile_version = collision_profile_version_;
    response.detail =
        "Franka load and approved collision profile are applied";
    return true;
  }

 private:
  const std::string robot_profile_id_;
  const std::string collision_profile_id_;
  const std::int32_t collision_profile_version_;
};

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "set_franka_load");
  ros::NodeHandle node_handle;
  ros::NodeHandle private_node_handle("~");

  std::string robot_config_ns;
  std::string collision_config_ns;
  std::string interface_namespace;
  if (!private_node_handle.getParam("robot_config_ns", robot_config_ns) ||
      !private_node_handle.getParam("collision_config_ns",
                                   collision_config_ns)) {
    ROS_FATAL("set_franka_load: robot_config_ns and collision_config_ns are "
              "required");
    return 1;
  }
  private_node_handle.param<std::string>(
      "interface_namespace", interface_namespace, "/space_assembly");

  std::string detail;
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          robot_config_ns, &detail)) {
    ROS_FATAL_STREAM("set_franka_load: invalid robot_config_ns: " << detail);
    return 1;
  }
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          collision_config_ns, &detail)) {
    ROS_FATAL_STREAM("set_franka_load: invalid collision_config_ns: "
                     << detail);
    return 1;
  }
  space_assembly_common::InterfaceNames interface_names;
  if (!space_assembly_common::makeInterfaceNames(
          interface_namespace, &interface_names, &detail)) {
    ROS_FATAL_STREAM("set_franka_load: invalid interface_namespace: "
                     << detail);
    return 1;
  }

  std::string legacy_franka_load_config_ns;
  private_node_handle.param<std::string>(
      "legacy_franka_load_config_ns", legacy_franka_load_config_ns, "");
  if (!legacy_franka_load_config_ns.empty()) {
    if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
            legacy_franka_load_config_ns, &detail)) {
      ROS_FATAL_STREAM("set_franka_load: invalid legacy config namespace: "
                       << detail);
      return 1;
    }
    ros::NodeHandle legacy_node_handle(legacy_franka_load_config_ns);
    XmlRpc::XmlRpcValue legacy_root;
    if (!legacy_node_handle.getParam("", legacy_root) ||
        !validateLegacyFrankaLoadConfig(legacy_root, &detail)) {
      ROS_FATAL_STREAM("set_franka_load: invalid explicit legacy config: "
                       << detail);
      return 1;
    }
    ROS_WARN_STREAM(
        "set_franka_load: legacy load/controller/collision values are "
        "migration-only and cannot override the canonical robot load or "
        "approved collision arrays (`"
        << legacy_franka_load_config_ns << "`)");
  }

  XmlRpc::XmlRpcValue robot_root;
  ros::NodeHandle robot_node_handle(robot_config_ns);
  if (!robot_node_handle.getParam("", robot_root)) {
    ROS_FATAL_STREAM("set_franka_load: robot profile namespace `"
                     << robot_config_ns << "` is missing");
    return 1;
  }
  space_assembly_common::RobotKinematicsProfile robot_profile;
  space_assembly_runtime::FrankaLoadConfig load_config;
  if (!space_assembly_common::parseRobotKinematicsProfile(
          robot_root, &robot_profile, &detail) ||
      !space_assembly_runtime::parseFrankaLoadConfig(
          robot_root, &load_config, &detail) ||
      !namespaceSelectsRobotProfile(robot_config_ns, robot_profile, &detail)) {
    ROS_FATAL_STREAM("set_franka_load: invalid robot profile snapshot: "
                     << detail);
    return 1;
  }

  XmlRpc::XmlRpcValue collision_root;
  ros::NodeHandle collision_node_handle(collision_config_ns);
  if (!collision_node_handle.getParam("", collision_root)) {
    ROS_FATAL_STREAM("set_franka_load: collision profile namespace `"
                     << collision_config_ns << "` is missing");
    return 1;
  }
  space_assembly_runtime::CollisionProfile collision_profile;
  if (!space_assembly_runtime::parseCollisionProfile(
          collision_root, &collision_profile, &detail) ||
      !namespaceSelectsCollisionProfile(
          collision_config_ns, collision_profile, &detail)) {
    ROS_FATAL_STREAM("set_franka_load: invalid collision profile snapshot: "
                     << detail);
    return 1;
  }

  if (!applyFrankaLoad(node_handle, load_config,
                       collision_profile.service.wait_timeout) ||
      !applyCollisionProfile(node_handle, collision_profile)) {
    return 1;
  }

  HardwareSafetyStatusProvider provider(
      robot_profile.profile_name, collision_profile.profile_id,
      static_cast<std::int32_t>(collision_profile.profile_version));
  ros::ServiceServer status_server = node_handle.advertiseService(
      interface_names.hardware_safety_status,
      &HardwareSafetyStatusProvider::handle, &provider);
  if (!status_server) {
    ROS_FATAL_STREAM("set_franka_load: failed to advertise live status `"
                     << interface_names.hardware_safety_status << "`");
    return 1;
  }
  ROS_INFO_STREAM("set_franka_load: hardware safety ready on `"
                  << interface_names.hardware_safety_status << "`");
  ros::spin();
  return 0;
}
