#include "space_assembly_control/admittance_controller_configuration.h"

#include <cmath>
#include <initializer_list>
#include <string>

#include <ros/node_handle.h>

namespace space_assembly_control {
namespace {

using XmlValue = XmlRpc::XmlRpcValue;

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

bool hasOnlyKeys(const XmlValue &value,
                 std::initializer_list<const char *> allowed,
                 const std::string &path, std::string *detail) {
  if (value.getType() != XmlValue::TypeStruct) {
    return fail(detail, path + ": expected struct");
  }
  for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
    bool known = false;
    for (const char *key : allowed) {
      if (iterator->first == key) {
        known = true;
        break;
      }
    }
    if (!known) {
      return fail(detail, path + "." + iterator->first + ": unknown key");
    }
  }
  return true;
}

bool requireKeys(const XmlValue &value,
                 std::initializer_list<const char *> required,
                 const std::string &path, std::string *detail) {
  for (const char *key : required) {
    if (!value.hasMember(key)) {
      return fail(detail, path + "." + key + ": missing required key");
    }
  }
  return true;
}

bool parseNumber(const XmlValue &value, const std::string &path, double *output,
                 std::string *detail) {
  if (output == nullptr) {
    return fail(detail, path + ": internal output is null");
  }
  double candidate = 0.0;
  if (value.getType() == XmlValue::TypeInt) {
    candidate = static_cast<int>(value);
  } else if (value.getType() == XmlValue::TypeDouble) {
    candidate = static_cast<double>(value);
  } else {
    return fail(detail, path + ": expected numeric value");
  }
  if (!std::isfinite(candidate)) {
    return fail(detail, path + ": value must be finite");
  }
  *output = candidate;
  return true;
}

bool parsePositive(const XmlValue &value, const std::string &path,
                   double *output, std::string *detail) {
  if (!parseNumber(value, path, output, detail)) {
    return false;
  }
  return *output > 0.0 || fail(detail, path + ": value must be positive");
}

bool parseNonnegative(const XmlValue &value, const std::string &path,
                      double *output, std::string *detail) {
  if (!parseNumber(value, path, output, detail)) {
    return false;
  }
  return *output >= 0.0 || fail(detail, path + ": value must be nonnegative");
}

bool parseBoolean(const XmlValue &value, const std::string &path, bool *output,
                  std::string *detail) {
  if (output == nullptr || value.getType() != XmlValue::TypeBoolean) {
    return fail(detail, path + ": expected boolean value");
  }
  *output = static_cast<bool>(value);
  return true;
}

template <int Size>
bool parseVector(const XmlValue &value, const std::string &path,
                 Eigen::Matrix<double, Size, 1> *output, std::string *detail) {
  if (output == nullptr || value.getType() != XmlValue::TypeArray ||
      value.size() != Size) {
    return fail(detail, path + ": expected numeric array of length " +
                            std::to_string(Size));
  }
  Eigen::Matrix<double, Size, 1> candidate;
  for (int index = 0; index < Size; ++index) {
    if (!parseNumber(value[index], path + "[" + std::to_string(index) + "]",
                     &candidate[index], detail)) {
      return false;
    }
  }
  *output = candidate;
  return true;
}

bool parseDiagonal(const XmlValue &value, const std::string &path,
                   bool strictly_positive, math::Matrix6d *output,
                   std::string *detail) {
  math::Vector6d diagonal;
  if (!parseVector<6>(value, path, &diagonal, detail)) {
    return false;
  }
  if ((strictly_positive && (diagonal.array() <= 0.0).any()) ||
      (!strictly_positive && (diagonal.array() < 0.0).any())) {
    return fail(detail, path + (strictly_positive
                                    ? ": all diagonal values must be positive"
                                    : ": diagonal values must be nonnegative"));
  }
  *output = diagonal.asDiagonal();
  return true;
}

bool parseDynamics(const XmlValue &value, AdmittanceDynamicsConfig *output,
                   std::string *detail) {
  const std::string path = "admittance.dynamics";
  if (!hasOnlyKeys(value,
                   {"mode", "virtual_inertia", "damping", "stiffness", "select",
                    "position_limit", "velocity_limit", "acceleration_limit",
                    "integration_max_step", "freeze_period"},
                   path, detail) ||
      !requireKeys(value,
                   {"mode", "virtual_inertia", "damping", "stiffness", "select",
                    "position_limit", "velocity_limit", "acceleration_limit",
                    "integration_max_step", "freeze_period"},
                   path, detail)) {
    return false;
  }
  if (value["mode"].getType() != XmlValue::TypeString) {
    return fail(detail, path + ".mode: expected string");
  }
  const std::string mode = static_cast<std::string>(value["mode"]);
  if (mode == "simplified") {
    output->mode = AdmittanceMode::kSimplified;
  } else if (mode == "commutative") {
    output->mode = AdmittanceMode::kCommutative;
  } else {
    return fail(detail, path + ".mode: expected simplified or commutative");
  }
  return parseDiagonal(value["virtual_inertia"], path + ".virtual_inertia",
                       true, &output->virtual_inertia, detail) &&
         parseDiagonal(value["damping"], path + ".damping", false,
                       &output->damping, detail) &&
         parseDiagonal(value["stiffness"], path + ".stiffness", false,
                       &output->stiffness, detail) &&
         parseVector<6>(value["select"], path + ".select", &output->select,
                        detail) &&
         parseVector<6>(value["position_limit"], path + ".position_limit",
                        &output->position_limit, detail) &&
         parseVector<6>(value["velocity_limit"], path + ".velocity_limit",
                        &output->velocity_limit, detail) &&
         parseVector<6>(value["acceleration_limit"],
                        path + ".acceleration_limit",
                        &output->acceleration_limit, detail) &&
         parsePositive(value["integration_max_step"],
                       path + ".integration_max_step",
                       &output->integration_max_step, detail) &&
         parsePositive(value["freeze_period"], path + ".freeze_period",
                       &output->freeze_period, detail);
}

bool parseWrench(const XmlValue &value,
                 AdmittanceControllerConfiguration *output,
                 std::string *detail) {
  const std::string path = "admittance.wrench";
  if (!hasOnlyKeys(value,
                   {"sign", "reference", "deadzone", "limit", "fresh_timeout",
                    "freeze_timeout"},
                   path, detail) ||
      !requireKeys(value,
                   {"sign", "reference", "deadzone", "limit", "fresh_timeout",
                    "freeze_timeout"},
                   path, detail)) {
    return false;
  }
  if (!parseVector<6>(value["sign"], path + ".sign",
                      &output->dynamics.wrench_sign, detail) ||
      !parseVector<6>(value["reference"], path + ".reference",
                      &output->dynamics.wrench_reference, detail) ||
      !parseVector<6>(value["deadzone"], path + ".deadzone",
                      &output->dynamics.wrench_deadzone, detail) ||
      !parseVector<6>(value["limit"], path + ".limit",
                      &output->dynamics.wrench_limit, detail) ||
      !parsePositive(value["fresh_timeout"], path + ".fresh_timeout",
                     &output->wrench_fresh_timeout, detail) ||
      !parsePositive(value["freeze_timeout"], path + ".freeze_timeout",
                     &output->wrench_freeze_timeout, detail)) {
    return false;
  }
  if (output->wrench_freeze_timeout <= output->wrench_fresh_timeout) {
    return fail(detail, path + ".freeze_timeout: must be greater than "
                               "fresh_timeout");
  }
  return true;
}

bool parseIk(const XmlValue &value, DifferentialIkConfig *output,
             std::string *detail) {
  const std::string path = "admittance.differential_ik";
  if (!hasOnlyKeys(value,
                   {"pose_error_gain", "task_velocity_limit", "nullspace_gain",
                    "damping_min", "damping_max", "singular_value_threshold",
                    "minimum_task_scale"},
                   path, detail) ||
      !requireKeys(value,
                   {"pose_error_gain", "task_velocity_limit", "nullspace_gain",
                    "damping_min", "damping_max", "singular_value_threshold",
                    "minimum_task_scale"},
                   path, detail)) {
    return false;
  }
  return parseVector<6>(value["pose_error_gain"], path + ".pose_error_gain",
                        &output->pose_error_gain, detail) &&
         parseVector<6>(value["task_velocity_limit"],
                        path + ".task_velocity_limit",
                        &output->task_velocity_limit, detail) &&
         parseNonnegative(value["nullspace_gain"], path + ".nullspace_gain",
                          &output->nullspace_gain, detail) &&
         parsePositive(value["damping_min"], path + ".damping_min",
                       &output->damping_min, detail) &&
         parsePositive(value["damping_max"], path + ".damping_max",
                       &output->damping_max, detail) &&
         parsePositive(value["singular_value_threshold"],
                       path + ".singular_value_threshold",
                       &output->singular_value_threshold, detail) &&
         parsePositive(value["minimum_task_scale"],
                       path + ".minimum_task_scale",
                       &output->minimum_task_scale, detail);
}

bool parseJointReference(const XmlValue &value,
                         JointReferenceLimiterConfig *output,
                         std::string *detail) {
  const std::string path = "admittance.joint_reference";
  if (!hasOnlyKeys(value,
                   {"position_lower", "position_upper", "velocity_limit",
                    "acceleration_limit", "jerk_limit", "position_step_limit",
                    "tracking_error_slowdown_start", "tracking_error_limit",
                    "freeze_period"},
                   path, detail) ||
      !requireKeys(value,
                   {"position_lower", "position_upper", "velocity_limit",
                    "acceleration_limit", "jerk_limit", "position_step_limit",
                    "tracking_error_slowdown_start", "tracking_error_limit",
                    "freeze_period"},
                   path, detail)) {
    return false;
  }
  return parseVector<7>(value["position_lower"], path + ".position_lower",
                        &output->position_lower, detail) &&
         parseVector<7>(value["position_upper"], path + ".position_upper",
                        &output->position_upper, detail) &&
         parseVector<7>(value["velocity_limit"], path + ".velocity_limit",
                        &output->velocity_limit, detail) &&
         parseVector<7>(value["acceleration_limit"],
                        path + ".acceleration_limit",
                        &output->acceleration_limit, detail) &&
         parseVector<7>(value["jerk_limit"], path + ".jerk_limit",
                        &output->jerk_limit, detail) &&
         parseVector<7>(value["position_step_limit"],
                        path + ".position_step_limit",
                        &output->position_step_limit, detail) &&
         parseVector<7>(value["tracking_error_slowdown_start"],
                        path + ".tracking_error_slowdown_start",
                        &output->tracking_error_slowdown_start, detail) &&
         parseVector<7>(value["tracking_error_limit"],
                        path + ".tracking_error_limit",
                        &output->tracking_error_limit, detail) &&
         parsePositive(value["freeze_period"], path + ".freeze_period",
                       &output->freeze_period, detail);
}

bool parseRuntime(const XmlValue &value,
                  AdmittanceControllerConfiguration *output,
                  std::string *detail) {
  const std::string path = "admittance.runtime";
  if (!hasOnlyKeys(value,
                   {"command_timeout", "status_publish_rate",
                    "diagnostics_enabled", "diagnostics_publish_rate"},
                   path, detail) ||
      !requireKeys(value,
                   {"command_timeout", "status_publish_rate",
                    "diagnostics_enabled", "diagnostics_publish_rate"},
                   path, detail)) {
    return false;
  }
  return parsePositive(value["command_timeout"], path + ".command_timeout",
                       &output->command_timeout, detail) &&
         parsePositive(value["status_publish_rate"],
                       path + ".status_publish_rate",
                       &output->status_publish_rate, detail) &&
         parseBoolean(value["diagnostics_enabled"],
                      path + ".diagnostics_enabled",
                      &output->diagnostics_enabled, detail) &&
         parsePositive(value["diagnostics_publish_rate"],
                       path + ".diagnostics_publish_rate",
                       &output->diagnostics_publish_rate, detail);
}

} // namespace

bool parseAdmittanceControllerConfiguration(
    const XmlRpc::XmlRpcValue &root, AdmittanceControllerConfiguration *output,
    std::string *detail) {
  if (output == nullptr) {
    return fail(detail, "admittance: output is null");
  }
  if (!hasOnlyKeys(root,
                   {"algorithm", "dynamics", "wrench", "differential_ik",
                    "joint_reference", "runtime"},
                   "admittance", detail) ||
      !requireKeys(root,
                   {"algorithm", "dynamics", "wrench", "differential_ik",
                    "joint_reference", "runtime"},
                   "admittance", detail)) {
    return false;
  }
  if (root["algorithm"].getType() != XmlValue::TypeString ||
      static_cast<std::string>(root["algorithm"]) != "admittance_position") {
    return fail(detail, "admittance.algorithm: expected admittance_position");
  }

  AdmittanceControllerConfiguration candidate;
  if (!parseDynamics(root["dynamics"], &candidate.dynamics, detail) ||
      !parseWrench(root["wrench"], &candidate, detail) ||
      !parseIk(root["differential_ik"], &candidate.ik, detail) ||
      !parseJointReference(root["joint_reference"], &candidate.joint_reference,
                           detail) ||
      !parseRuntime(root["runtime"], &candidate, detail)) {
    return false;
  }

  const Se3AdmittanceDynamics dynamics(candidate.dynamics);
  const DifferentialIk ik(candidate.ik);
  const JointReferenceLimiter limiter(candidate.joint_reference);
  if (!dynamics.valid()) {
    return fail(detail, "admittance.dynamics: internally inconsistent");
  }
  if (!ik.valid()) {
    return fail(detail, "admittance.differential_ik: internally inconsistent");
  }
  if (!limiter.valid()) {
    return fail(detail, "admittance.joint_reference: internally inconsistent");
  }

  *output = candidate;
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadAdmittanceControllerConfiguration(
    const ros::NodeHandle &controller_nh,
    AdmittanceControllerConfiguration *output, std::string *detail) {
  XmlRpc::XmlRpcValue root;
  if (!controller_nh.getParam("", root)) {
    return fail(detail, "admittance controller parameter root is missing");
  }
  return parseAdmittanceControllerConfiguration(root, output, detail);
}

} // namespace space_assembly_control
