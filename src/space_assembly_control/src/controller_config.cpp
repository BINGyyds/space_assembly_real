#include "space_assembly_control/controller_config.h"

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

bool parsePositiveSize(const XmlValue &value, const std::string &path,
                       std::size_t *output, std::string *detail) {
  if (output == nullptr || value.getType() != XmlValue::TypeInt) {
    return fail(detail, path + ": expected positive integer");
  }
  const int candidate = static_cast<int>(value);
  if (candidate <= 0) {
    return fail(detail, path + ": value must be positive");
  }
  *output = static_cast<std::size_t>(candidate);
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

bool parseDynamics(const XmlValue &value, AdmittanceAlgorithmConfig *output,
                   std::string *detail) {
  const std::string path = "admittance.dynamics";
  if (!hasOnlyKeys(value,
                   {"virtual_inertia", "damping", "stiffness", "select",
                    "integration_max_step", "freeze_period"},
                   path, detail) ||
      !requireKeys(value,
                   {"virtual_inertia", "damping", "stiffness", "select",
                    "integration_max_step", "freeze_period"},
                   path, detail)) {
    return false;
  }
  return parseDiagonal(value["virtual_inertia"], path + ".virtual_inertia",
                       true, &output->virtual_inertia, detail) &&
         parseDiagonal(value["damping"], path + ".damping", false,
                       &output->damping, detail) &&
         parseDiagonal(value["stiffness"], path + ".stiffness", false,
                       &output->stiffness, detail) &&
         parseVector<6>(value["select"], path + ".select", &output->select,
                        detail) &&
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
                   {"sign", "reference", "deadzone", "loss_decay_time_constant",
                    "fresh_timeout"},
                   path, detail) ||
      !requireKeys(value,
                   {"sign", "reference", "deadzone", "loss_decay_time_constant",
                    "fresh_timeout"},
                   path, detail)) {
    return false;
  }
  if (!parseVector<6>(value["sign"], path + ".sign",
                      &output->algorithm.wrench_sign, detail) ||
      !parseVector<6>(value["reference"], path + ".reference",
                      &output->algorithm.wrench_reference, detail) ||
      !parseVector<6>(value["deadzone"], path + ".deadzone",
                      &output->algorithm.wrench_deadzone, detail) ||
      !parsePositive(
          value["loss_decay_time_constant"], path + ".loss_decay_time_constant",
          &output->algorithm.wrench_loss_decay_time_constant, detail) ||
      !parsePositive(value["fresh_timeout"], path + ".fresh_timeout",
                     &output->wrench_fresh_timeout, detail)) {
    return false;
  }
  return true;
}

bool parseAxialContactSupport(const XmlValue &value,
                              AxialContactSupportConfig *output,
                              std::string *detail) {
  const std::string path = "admittance.axial_contact_support";
  if (!hasOnlyKeys(
          value,
          {"weak_force_norm", "recovered_force_norm", "high_release_force_norm",
           "high_force_norm", "abort_force_norm", "weak_dwell",
           "recovered_dwell", "high_dwell", "insertion_speed", "release_speed",
           "max_insertion_offset", "max_release_offset", "source_timeout"},
          path, detail) ||
      !requireKeys(
          value,
          {"weak_force_norm", "recovered_force_norm", "high_release_force_norm",
           "high_force_norm", "abort_force_norm", "weak_dwell",
           "recovered_dwell", "high_dwell", "insertion_speed", "release_speed",
           "max_insertion_offset", "max_release_offset", "source_timeout"},
          path, detail)) {
    return false;
  }
  AxialContactSupportConfig candidate;
  if (!parseNonnegative(value["weak_force_norm"], path + ".weak_force_norm",
                        &candidate.weak_force_norm, detail) ||
      !parsePositive(value["recovered_force_norm"],
                     path + ".recovered_force_norm",
                     &candidate.recovered_force_norm, detail) ||
      !parsePositive(value["high_release_force_norm"],
                     path + ".high_release_force_norm",
                     &candidate.high_release_force_norm, detail) ||
      !parsePositive(value["high_force_norm"], path + ".high_force_norm",
                     &candidate.high_force_norm, detail) ||
      !parsePositive(value["abort_force_norm"], path + ".abort_force_norm",
                     &candidate.abort_force_norm, detail) ||
      !parsePositive(value["weak_dwell"], path + ".weak_dwell",
                     &candidate.weak_dwell, detail) ||
      !parsePositive(value["recovered_dwell"], path + ".recovered_dwell",
                     &candidate.recovered_dwell, detail) ||
      !parsePositive(value["high_dwell"], path + ".high_dwell",
                     &candidate.high_dwell, detail) ||
      !parsePositive(value["insertion_speed"], path + ".insertion_speed",
                     &candidate.insertion_speed, detail) ||
      !parsePositive(value["release_speed"], path + ".release_speed",
                     &candidate.release_speed, detail) ||
      !parsePositive(value["max_insertion_offset"],
                     path + ".max_insertion_offset",
                     &candidate.max_insertion_offset, detail) ||
      !parsePositive(value["max_release_offset"], path + ".max_release_offset",
                     &candidate.max_release_offset, detail) ||
      !parsePositive(value["source_timeout"], path + ".source_timeout",
                     &candidate.source_timeout, detail)) {
    return false;
  }
  if (!AxialContactSupport(candidate).valid()) {
    return fail(detail, path + ": thresholds or bounds are inconsistent");
  }
  *output = candidate;
  return true;
}

bool parseIk(const XmlValue &value, DifferentialIkConfig *output,
             std::string *detail) {
  const std::string path = "admittance.differential_ik";
  if (!hasOnlyKeys(value, {"tracking_error_gain", "damping"}, path, detail) ||
      !requireKeys(value, {"tracking_error_gain", "damping"}, path, detail)) {
    return false;
  }
  return parseVector<6>(value["tracking_error_gain"],
                        path + ".tracking_error_gain",
                        &output->tracking_error_gain, detail) &&
         parsePositive(value["damping"], path + ".damping", &output->damping,
                       detail);
}

bool ikConfigurationValid(const DifferentialIkConfig &config) noexcept {
  return config.tracking_error_gain.allFinite() &&
         (config.tracking_error_gain.array() >= 0.0).all() &&
         std::isfinite(config.damping) && config.damping > 0.0;
}

bool parseJointReference(const XmlValue &value,
                         JointReferenceLimiterConfig *output,
                         std::string *detail) {
  const std::string path = "admittance.joint_reference";
  if (!hasOnlyKeys(value, {"position_lower", "position_upper"}, path, detail) ||
      !requireKeys(value, {"position_lower", "position_upper"}, path, detail)) {
    return false;
  }
  return parseVector<7>(value["position_lower"], path + ".position_lower",
                        &output->position_lower, detail) &&
         parseVector<7>(value["position_upper"], path + ".position_upper",
                        &output->position_upper, detail);
}

bool parseTrajectoryValidation(const XmlValue &value, const std::string &path,
                               TrajectoryValidationLimits *output,
                               std::string *detail) {
  if (!hasOnlyKeys(value, {"max_points", "max_duration"}, path, detail) ||
      !requireKeys(value, {"max_points", "max_duration"}, path, detail)) {
    return false;
  }
  return parsePositiveSize(value["max_points"], path + ".max_points",
                           &output->max_points, detail) &&
         parsePositive(value["max_duration"], path + ".max_duration",
                       &output->max_duration, detail);
}

bool parseImpedanceNullspace(const XmlValue &value,
                             ImpedanceControllerConfiguration *output,
                             std::string *detail) {
  const std::string path = "impedance.nullspace";
  if (!hasOnlyKeys(value, {"stiffness", "damping"}, path, detail) ||
      !requireKeys(value, {"stiffness", "damping"}, path, detail)) {
    return false;
  }
  return parseNonnegative(value["stiffness"], path + ".stiffness",
                          &output->nullspace_stiffness, detail) &&
         parseNonnegative(value["damping"], path + ".damping",
                          &output->nullspace_damping, detail);
}

bool parseImpedanceTorqueLimits(const XmlValue &value,
                                ImpedanceControllerConfiguration *output,
                                std::string *detail) {
  const math::Vector7d approved_absolute =
      (math::Vector7d() << 60.0, 60.0, 60.0, 60.0, 10.0, 10.0, 10.0).finished();
  const math::Vector7d approved_rate = math::Vector7d::Constant(800.0);
  const std::string path = "impedance.torque_limits";
  if (!hasOnlyKeys(value, {"absolute", "rate"}, path, detail) ||
      !requireKeys(value, {"absolute", "rate"}, path, detail) ||
      !parseVector<7>(value["absolute"], path + ".absolute",
                      &output->absolute_torque_limit, detail) ||
      !parseVector<7>(value["rate"], path + ".rate", &output->max_torque_rate,
                      detail)) {
    return false;
  }
  if ((output->absolute_torque_limit.array() <= 0.0).any() ||
      (output->max_torque_rate.array() <= 0.0).any()) {
    return fail(detail, path + ": all limits must be positive");
  }
  if ((output->absolute_torque_limit.array() > approved_absolute.array())
          .any() ||
      (output->max_torque_rate.array() > approved_rate.array()).any()) {
    return fail(detail, path + ": exceeds approved true-machine limits");
  }
  return true;
}

} // namespace

bool parseAdmittanceControllerConfiguration(
    const XmlRpc::XmlRpcValue &root, AdmittanceAlgorithmType algorithm_type,
    AdmittanceControllerConfiguration *output, std::string *detail) {
  if (output == nullptr) {
    return fail(detail, "admittance: output is null");
  }
  if (!hasOnlyKeys(root,
                   {"dynamics", "wrench", "differential_ik", "joint_reference",
                    "trajectory_validation", "axial_contact_support"},
                   "admittance", detail) ||
      !requireKeys(root,
                   {"dynamics", "wrench", "differential_ik", "joint_reference",
                    "trajectory_validation", "axial_contact_support"},
                   "admittance", detail)) {
    return false;
  }

  AdmittanceControllerConfiguration candidate;
  candidate.algorithm.type = algorithm_type;
  if (!parseDynamics(root["dynamics"], &candidate.algorithm, detail) ||
      !parseWrench(root["wrench"], &candidate, detail) ||
      !parseIk(root["differential_ik"], &candidate.ik, detail) ||
      !parseAxialContactSupport(root["axial_contact_support"],
                                &candidate.axial_contact_support, detail) ||
      !parseJointReference(root["joint_reference"], &candidate.joint_reference,
                           detail) ||
      !parseTrajectoryValidation(root["trajectory_validation"],
                                 "admittance.trajectory_validation",
                                 &candidate.trajectory_validation, detail)) {
    return false;
  }

  const AdmittanceAlgorithm algorithm(candidate.algorithm);
  const JointReferenceLimiter limiter(candidate.joint_reference);
  if (!algorithm.valid()) {
    return fail(detail, "admittance.dynamics: internally inconsistent");
  }
  if (!ikConfigurationValid(candidate.ik)) {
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
    AdmittanceAlgorithmType algorithm_type,
    AdmittanceControllerConfiguration *output, std::string *detail) {
  XmlRpc::XmlRpcValue root;
  if (!controller_nh.getParam("", root)) {
    return fail(detail, "admittance controller parameter root is missing");
  }
  return parseAdmittanceControllerConfiguration(root, algorithm_type, output,
                                                detail);
}

bool parseImpedanceControllerConfiguration(
    const XmlRpc::XmlRpcValue &root, ImpedanceControllerConfiguration *output,
    std::string *detail) {
  if (output == nullptr) {
    return fail(detail, "impedance: output is null");
  }
  if (!hasOnlyKeys(root,
                   {"stiffness", "damping", "nullspace",
                    "pseudoinverse_damping", "torque_limits", "freeze_period",
                    "trajectory_validation"},
                   "impedance", detail) ||
      !requireKeys(root,
                   {"stiffness", "damping", "nullspace",
                    "pseudoinverse_damping", "torque_limits", "freeze_period",
                    "trajectory_validation"},
                   "impedance", detail)) {
    return false;
  }

  ImpedanceControllerConfiguration candidate;
  if (!parseDiagonal(root["stiffness"], "impedance.stiffness", true,
                     &candidate.stiffness, detail) ||
      !parseDiagonal(root["damping"], "impedance.damping", false,
                     &candidate.damping, detail) ||
      !parseImpedanceNullspace(root["nullspace"], &candidate, detail) ||
      !parsePositive(root["pseudoinverse_damping"],
                     "impedance.pseudoinverse_damping",
                     &candidate.pseudoinverse_damping, detail) ||
      !parseImpedanceTorqueLimits(root["torque_limits"], &candidate, detail) ||
      !parsePositive(root["freeze_period"], "impedance.freeze_period",
                     &candidate.freeze_period, detail) ||
      !parseTrajectoryValidation(root["trajectory_validation"],
                                 "impedance.trajectory_validation",
                                 &candidate.trajectory_validation, detail)) {
    return false;
  }
  if (candidate.freeze_period > 0.005) {
    return fail(detail, "impedance.freeze_period: must not exceed 0.005");
  }

  *output = candidate;
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadImpedanceControllerConfiguration(
    const ros::NodeHandle &controller_nh,
    ImpedanceControllerConfiguration *output, std::string *detail) {
  XmlRpc::XmlRpcValue root;
  if (!controller_nh.getParam("", root)) {
    return fail(detail, "impedance controller parameter root is missing");
  }
  return parseImpedanceControllerConfiguration(root, output, detail);
}

} // namespace space_assembly_control
