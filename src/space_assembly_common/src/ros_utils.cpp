#include "space_assembly_common/ros_utils.h"
#include "space_assembly_common/robot_config.h"

// ROS 接口名实现。
#include <algorithm>
#include <array>
#include <utility>


namespace space_assembly_common {
namespace {

bool failInterfaceNames(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

bool failMaintenanceConfig(std::string *detail,
                           const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

std::string joinInterface(const std::string &root, const char *relative_name) {
  return root + "/" + relative_name;
}

}  // namespace

bool makeInterfaceNames(const std::string &interface_namespace,
                        InterfaceNames *names, std::string *detail) {
  if (names == nullptr) {
    return failInterfaceNames(detail, "interface_names output pointer is null");
  }

  std::string canonical_namespace = interface_namespace;
  if (canonical_namespace.size() > 1 &&
      canonical_namespace.back() == '/') {
    canonical_namespace.pop_back();
  }

  std::string namespace_detail;
  if (!validateAbsoluteRobotConfigNamespace(canonical_namespace,
                                            &namespace_detail)) {
    return failInterfaceNames(detail, "interface_namespace '" + interface_namespace +
                            "': " + namespace_detail);
  }

  InterfaceNames candidate;
  candidate.trajectory =
      joinInterface(canonical_namespace, "control/trajectory");
  candidate.controller_status =
      joinInterface(canonical_namespace, "control/status");
  candidate.controller_cancel =
      joinInterface(canonical_namespace, "control/cancel");
  candidate.controller_diagnostics =
      joinInterface(canonical_namespace, "control/diagnostics");
  candidate.admittance_diagnostics =
      joinInterface(canonical_namespace, "control/admittance_diagnostics");
  candidate.planner_command =
      joinInterface(canonical_namespace, "planner/command");
  candidate.planner_status =
      joinInterface(canonical_namespace, "planner/status");
  candidate.raw_wrench =
      joinInterface(canonical_namespace, "ft_sensor/raw");
  candidate.contact_wrench =
      joinInterface(canonical_namespace, "ft_sensor/contact_wrench");
  candidate.contact_state =
      joinInterface(canonical_namespace, "data/contact_state");
  candidate.trajectory_error =
      joinInterface(canonical_namespace, "data/trajectory_error");
  candidate.hardware_safety_status =
      joinInterface(canonical_namespace, "hardware/safety_status");
  candidate.benchmark_status =
      joinInterface(canonical_namespace, "benchmark/status");
  candidate.benchmark_cancel =
      joinInterface(canonical_namespace, "benchmark/cancel");

  *names = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool validateMaintenanceConfigEnvelope(
    const XmlRpc::XmlRpcValue &maintenance_config, std::string *detail) {
  using XmlValue = XmlRpc::XmlRpcValue;
  if (maintenance_config.getType() != XmlValue::TypeStruct) {
    return failMaintenanceConfig(detail,
                                 "maintenance: root must be a struct");
  }
  constexpr std::array<const char *, 4> kRequiredKeys = {
      "schema_version", "reset_home", "ft_calibration",
      "ft_joint_calibration"};
  for (auto iterator = maintenance_config.begin();
       iterator != maintenance_config.end(); ++iterator) {
    const bool known =
        std::find(kRequiredKeys.begin(), kRequiredKeys.end(),
                  iterator->first) != kRequiredKeys.end();
    if (!known) {
      return failMaintenanceConfig(
          detail, "maintenance." + iterator->first + ": unknown key");
    }
  }
  for (const char *key : kRequiredKeys) {
    if (!maintenance_config.hasMember(key)) {
      return failMaintenanceConfig(
          detail, "maintenance." + std::string(key) + ": missing required key");
    }
  }
  const XmlValue &schema_version = maintenance_config["schema_version"];
  if (schema_version.getType() != XmlValue::TypeInt ||
      static_cast<int>(schema_version) != 1) {
    return failMaintenanceConfig(
        detail, "maintenance.schema_version: expected integer 1");
  }
  for (const char *key : {"reset_home", "ft_calibration",
                          "ft_joint_calibration"}) {
    if (maintenance_config[key].getType() != XmlValue::TypeStruct) {
      return failMaintenanceConfig(
          detail, "maintenance." + std::string(key) + ": expected struct");
    }
  }
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadFixedMaintenanceConfig(const ros::NodeHandle &maintenance_nh,
                                XmlRpc::XmlRpcValue *maintenance_config,
                                std::string *detail) {
  constexpr const char *kMaintenanceConfigNamespace =
      "/space_assembly/config/maintenance";
  if (maintenance_config == nullptr) {
    return failMaintenanceConfig(detail,
                                 "maintenance: output pointer is null");
  }
  if (maintenance_nh.getNamespace() != kMaintenanceConfigNamespace) {
    return failMaintenanceConfig(
        detail, "maintenance: must be read from fixed parameter root " +
                    std::string(kMaintenanceConfigNamespace) + "");
  }
  XmlRpc::XmlRpcValue candidate;
  if (!maintenance_nh.getParam("", candidate)) {
    return failMaintenanceConfig(detail,
                                 "Parameter ");
  }
  if (!validateMaintenanceConfigEnvelope(candidate, detail)) {
    return false;
  }
  *maintenance_config = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

}  // namespace space_assembly_common

// ROS 参数读取实现。
#include <ros/console.h>


namespace space_assembly_common {
namespace ros_params {

bool readVectorParam(const ros::NodeHandle &node_handle, const std::string &name,
                     const std::vector<double> &default_value, std::vector<double> *value) {
    if (value == nullptr) {
        return false;
    }

    if (!node_handle.getParam(name, *value)) {
        *value = default_value;
        return true;
    }
    if (value->size() != default_value.size()) {
        ROS_ERROR_STREAM("/" << node_handle.getNamespace() << "/" << name << " values" << default_value.size());
        return false;
    }
    return true;
}

bool readVector6Param(const ros::NodeHandle &node_handle, const std::string &name,
                      const lie_group::Vector6d &default_value, lie_group::Vector6d *value) {
    if (value == nullptr) {
        return false;
    }

    std::vector<double> default_values;
    default_values.reserve(lie_group::kTaskDof);
    for (Eigen::Index index = 0; index < default_value.size(); ++index) {
        default_values.push_back(default_value[index]);
    }

    std::vector<double> values;
    if (!readVectorParam(node_handle, name, default_values, &values)) {
        return false;
    }
    for (std::size_t index = 0; index < values.size(); ++index) {
        (*value)[static_cast<Eigen::Index>(index)] = values[index];
    }
    return true;
}

} // namespace ros_params
} // namespace space_assembly_common
