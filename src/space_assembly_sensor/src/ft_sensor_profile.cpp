#include "space_assembly_sensor/ft_sensor_profile.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <sstream>
#include <utility>
#include <vector>

#include <ros/node_handle.h>

namespace space_assembly_sensor {
namespace {

using XmlValue = XmlRpc::XmlRpcValue;
constexpr double kSo3Tolerance = 1.0e-6;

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
    const bool known =
        std::any_of(allowed.begin(), allowed.end(), [&](const char *key) {
          return iterator->first == key;
        });
    if (!known) {
      return fail(detail, path + "." + iterator->first + ": unknown key");
    }
  }
  return true;
}

bool requireMember(const XmlValue &value, const std::string &key,
                   const std::string &path, std::string *detail) {
  return value.hasMember(key) ||
         fail(detail, path + "." + key + ": missing required key");
}

bool parseString(const XmlValue &value, const std::string &path,
                 std::string *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeString) {
    return fail(detail, path + ": expected non-empty string");
  }
  const std::string candidate = static_cast<std::string>(value);
  if (candidate.empty()) {
    return fail(detail, path + ": value must be non-empty");
  }
  *output = candidate;
  return true;
}

bool parseNumber(const XmlValue &value, const std::string &path, double *output,
                 std::string *detail) {
  double candidate = 0.0;
  if (value.getType() == XmlValue::TypeInt) {
    candidate = static_cast<int>(value);
  } else if (value.getType() == XmlValue::TypeDouble) {
    candidate = static_cast<double>(value);
  } else {
    return fail(detail, path + ": expected int or double");
  }
  if (!std::isfinite(candidate)) {
    return fail(detail, path + ": value must be finite");
  }
  *output = candidate;
  return true;
}

bool parseNumberArray(const XmlValue &value, int size, const std::string &path,
                      std::vector<double> *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeArray || value.size() != size) {
    std::ostringstream message;
    message << path << ": expected numeric array length " << size;
    return fail(detail, message.str());
  }
  std::vector<double> candidate(static_cast<std::size_t>(size));
  for (int index = 0; index < size; ++index) {
    std::ostringstream element_path;
    element_path << path << '[' << index << ']';
    if (!parseNumber(value[index], element_path.str(),
                     &candidate[static_cast<std::size_t>(index)], detail)) {
      return false;
    }
  }
  *output = std::move(candidate);
  return true;
}

bool parseBool(const XmlValue &value, const std::string &path, bool *output,
               std::string *detail) {
  if (value.getType() != XmlValue::TypeBoolean) {
    return fail(detail, path + ": expected bool");
  }
  *output = static_cast<bool>(value);
  return true;
}

bool parseExactInteger(const XmlValue &value, const std::string &path,
                       int expected, int *output, std::string *detail) {
  if (value.getType() != XmlValue::TypeInt) {
    return fail(detail, path + ": expected integer");
  }
  const int candidate = static_cast<int>(value);
  if (candidate != expected) {
    std::ostringstream message;
    message << path << ": expected exact integer " << expected;
    return fail(detail, message.str());
  }
  *output = candidate;
  return true;
}

bool validateRotation(const Eigen::Matrix3d &rotation, const std::string &path,
                      std::string *detail) {
  const double orthogonality_error =
      (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm();
  if (!std::isfinite(orthogonality_error) ||
      !(orthogonality_error < kSo3Tolerance)) {
    return fail(detail, path + ": orthogonality error must be < 1e-6");
  }
  const double determinant_error = std::abs(rotation.determinant() - 1.0);
  if (!std::isfinite(determinant_error) ||
      !(determinant_error < kSo3Tolerance)) {
    return fail(detail, path + ": determinant error must be < 1e-6");
  }
  return true;
}

void copyMount(const FtSensorMountProfile &mount, FtSensorProfile *profile) {
  profile->robot = mount.robot;
  profile->sensor_frame_id = mount.sensor_frame_id;
  profile->sensor_id = mount.sensor_id;
  profile->rotation_tcp_sensor = mount.rotation_tcp_sensor;
  profile->position_tcp_sensor = mount.position_tcp_sensor;
  profile->gravity_base = mount.gravity_base;
}

bool namespaceMatchesProfile(const ros::NodeHandle &robot_nh,
                             const XmlValue &root, std::string *detail) {
  const std::string profile_namespace = robot_nh.getNamespace();
  std::string namespace_detail;
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          profile_namespace, &namespace_detail)) {
    return fail(detail, "robot profile namespace '" + profile_namespace +
                            "': " + namespace_detail);
  }
  const std::string leaf =
      profile_namespace.substr(profile_namespace.find_last_of('/') + 1);
  const std::string name = static_cast<std::string>(root["profile_name"]);
  if (leaf != name) {
    return fail(detail, "robot profile namespace '" + profile_namespace +
                            "': profile_name '" + name +
                            "' does not match namespace leaf '" + leaf + "'");
  }
  return true;
}

template <typename Profile, typename Parser>
bool loadProfile(const ros::NodeHandle &robot_nh, Profile *profile,
                 std::string *detail, Parser parser) {
  if (profile == nullptr) {
    return fail(detail, "FT sensor profile output: profile pointer is null");
  }
  const std::string profile_namespace = robot_nh.getNamespace();
  std::string namespace_detail;
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          profile_namespace, &namespace_detail)) {
    return fail(detail, "robot profile namespace '" + profile_namespace +
                            "': " + namespace_detail);
  }
  XmlValue root;
  if (!robot_nh.getParam("", root)) {
    return fail(detail, "robot profile namespace '" + profile_namespace +
                            "': namespace root is missing");
  }
  Profile candidate;
  std::string parse_detail;
  if (!parser(root, &candidate, &parse_detail)) {
    return fail(detail, "robot profile namespace '" + profile_namespace +
                            "': " + parse_detail);
  }
  if (!namespaceMatchesProfile(robot_nh, root, detail)) {
    return false;
  }
  *profile = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool finiteCalibrationVectors(const FtSensorCalibrationResult &calibration) {
  return calibration.center_of_mass_tcp.allFinite() &&
         calibration.force_bias_tcp.allFinite() &&
         calibration.torque_bias_tcp.allFinite();
}

}  // namespace

bool parseFtSensorMountProfile(const XmlRpc::XmlRpcValue &robot_profile,
                               FtSensorMountProfile *profile,
                               std::string *detail) {
  if (profile == nullptr) {
    return fail(detail, "FT sensor mount output: profile pointer is null");
  }

  FtSensorMountProfile candidate;
  std::string envelope_detail;
  if (!space_assembly_common::parseRobotKinematicsProfile(
          robot_profile, &candidate.robot, &envelope_detail)) {
    return fail(detail, envelope_detail);
  }
  if (!robot_profile.hasMember("sensor_extrinsics") ||
      !robot_profile.hasMember("gravity")) {
    return fail(detail,
                "robot_profile: sensor_extrinsics and gravity are required");
  }

  const XmlValue &sensor = robot_profile["sensor_extrinsics"];
  if (!hasOnlyKeys(sensor,
                   {"sensor_frame_id", "sensor_id", "rotation_tcp_sensor",
                    "position_tcp_sensor"},
                   "robot_profile.sensor_extrinsics", detail)) {
    return false;
  }
  for (const char *key :
       {"sensor_frame_id", "rotation_tcp_sensor", "position_tcp_sensor"}) {
    if (!requireMember(sensor, key, "robot_profile.sensor_extrinsics", detail)) {
      return false;
    }
  }
  if (!parseString(sensor["sensor_frame_id"],
                   "robot_profile.sensor_extrinsics.sensor_frame_id",
                   &candidate.sensor_frame_id, detail)) {
    return false;
  }
  if (candidate.sensor_frame_id.front() == '/') {
    return fail(detail,
                "robot_profile.sensor_extrinsics.sensor_frame_id: TF frame "
                "must not start with '/'");
  }
  if (candidate.sensor_frame_id == candidate.robot.base_frame_id ||
      candidate.sensor_frame_id == candidate.robot.ee_frame_id ||
      candidate.sensor_frame_id == candidate.robot.tcp.frame_id) {
    return fail(detail,
                "robot_profile.sensor_extrinsics.sensor_frame_id: sensor "
                "frame must differ from base, EE and TCP frames");
  }
  if (sensor.hasMember("sensor_id") &&
      !parseString(sensor["sensor_id"],
                   "robot_profile.sensor_extrinsics.sensor_id",
                   &candidate.sensor_id, detail)) {
    return false;
  }

  std::vector<double> rotation;
  std::vector<double> position;
  if (!parseNumberArray(sensor["rotation_tcp_sensor"], 9,
                        "robot_profile.sensor_extrinsics.rotation_tcp_sensor",
                        &rotation, detail) ||
      !parseNumberArray(sensor["position_tcp_sensor"], 3,
                        "robot_profile.sensor_extrinsics.position_tcp_sensor",
                        &position, detail)) {
    return false;
  }
  for (Eigen::Index row = 0; row < 3; ++row) {
    for (Eigen::Index column = 0; column < 3; ++column) {
      candidate.rotation_tcp_sensor(row, column) =
          rotation[static_cast<std::size_t>(3 * row + column)];
    }
  }
  if (!validateRotation(candidate.rotation_tcp_sensor,
                        "robot_profile.sensor_extrinsics.rotation_tcp_sensor",
                        detail)) {
    return false;
  }
  candidate.position_tcp_sensor =
      Eigen::Vector3d(position[0], position[1], position[2]);

  const XmlValue &gravity = robot_profile["gravity"];
  if (!hasOnlyKeys(gravity, {"base"}, "robot_profile.gravity", detail) ||
      !requireMember(gravity, "base", "robot_profile.gravity", detail)) {
    return false;
  }
  std::vector<double> gravity_values;
  if (!parseNumberArray(gravity["base"], 3, "robot_profile.gravity.base",
                        &gravity_values, detail)) {
    return false;
  }
  candidate.gravity_base = Eigen::Vector3d(
      gravity_values[0], gravity_values[1], gravity_values[2]);
  const double gravity_norm = candidate.gravity_base.norm();
  if (!std::isfinite(gravity_norm) || !(gravity_norm > 0.0)) {
    return fail(detail,
                "robot_profile.gravity.base: norm must be finite and positive");
  }

  *profile = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadFtSensorMountProfile(const ros::NodeHandle &robot_nh,
                              FtSensorMountProfile *profile,
                              std::string *detail) {
  return loadProfile(robot_nh, profile, detail, parseFtSensorMountProfile);
}

bool parseFtSensorProfile(const XmlRpc::XmlRpcValue &robot_profile,
                          FtSensorProfile *profile, std::string *detail) {
  if (profile == nullptr) {
    return fail(detail, "FT sensor profile output: profile pointer is null");
  }
  FtSensorMountProfile mount;
  std::string mount_detail;
  if (!parseFtSensorMountProfile(robot_profile, &mount, &mount_detail)) {
    return fail(detail, mount_detail);
  }
  if (!robot_profile.hasMember("ft_compensation_calibration")) {
    return fail(detail,
                "robot_profile.ft_compensation_calibration: missing required "
                "key");
  }
  const XmlValue &calibration = robot_profile["ft_compensation_calibration"];
  if (!hasOnlyKeys(
          calibration,
          {"approved", "valid", "source", "mass", "center_of_mass_tcp",
           "force_bias_tcp", "torque_bias_tcp", "sensor_id",
           "calibration_version", "force_rmse", "torque_rmse",
           "condition_number", "sample_count"},
          "robot_profile.ft_compensation_calibration", detail)) {
    return false;
  }
  for (const char *key : {"approved", "valid", "mass", "center_of_mass_tcp",
                          "force_bias_tcp", "torque_bias_tcp"}) {
    if (!requireMember(calibration, key,
                       "robot_profile.ft_compensation_calibration", detail)) {
      return false;
    }
  }

  FtSensorProfile candidate;
  copyMount(mount, &candidate);
  if (!parseBool(calibration["approved"],
                 "robot_profile.ft_compensation_calibration.approved",
                 &candidate.calibration.approved, detail) ||
      !parseBool(calibration["valid"],
                 "robot_profile.ft_compensation_calibration.valid",
                 &candidate.calibration.valid, detail) ||
      !parseNumber(calibration["mass"],
                   "robot_profile.ft_compensation_calibration.mass",
                   &candidate.calibration.mass, detail)) {
    return false;
  }

  std::vector<double> center;
  std::vector<double> force_bias;
  std::vector<double> torque_bias;
  if (!parseNumberArray(
          calibration["center_of_mass_tcp"], 3,
          "robot_profile.ft_compensation_calibration.center_of_mass_tcp",
          &center, detail) ||
      !parseNumberArray(
          calibration["force_bias_tcp"], 3,
          "robot_profile.ft_compensation_calibration.force_bias_tcp",
          &force_bias, detail) ||
      !parseNumberArray(
          calibration["torque_bias_tcp"], 3,
          "robot_profile.ft_compensation_calibration.torque_bias_tcp",
          &torque_bias, detail)) {
    return false;
  }
  candidate.calibration.center_of_mass_tcp =
      Eigen::Vector3d(center[0], center[1], center[2]);
  candidate.calibration.force_bias_tcp =
      Eigen::Vector3d(force_bias[0], force_bias[1], force_bias[2]);
  candidate.calibration.torque_bias_tcp =
      Eigen::Vector3d(torque_bias[0], torque_bias[1], torque_bias[2]);

  constexpr const char *metadata[] = {
      "sensor_id",       "calibration_version", "force_rmse",
      "torque_rmse",     "condition_number",    "sample_count",
  };
  int metadata_count = 0;
  for (const char *key : metadata) {
    metadata_count += calibration.hasMember(key) ? 1 : 0;
  }
  const bool complete_metadata = metadata_count == 6;
  if (metadata_count != 0 && !complete_metadata) {
    return fail(detail,
                "robot_profile.ft_compensation_calibration: verification "
                "metadata must be all present or all absent");
  }
  if ((candidate.calibration.approved || candidate.calibration.valid) &&
      !complete_metadata) {
    return fail(detail,
                "robot_profile.ft_compensation_calibration: approved or valid "
                "calibration requires complete verification metadata");
  }
  if (complete_metadata) {
    if (!parseString(calibration["sensor_id"],
                     "robot_profile.ft_compensation_calibration.sensor_id",
                     &candidate.calibration.sensor_id, detail) ||
        !parseExactInteger(
            calibration["calibration_version"],
            "robot_profile.ft_compensation_calibration.calibration_version", 1,
            &candidate.calibration.calibration_version, detail) ||
        !parseNumber(calibration["force_rmse"],
                     "robot_profile.ft_compensation_calibration.force_rmse",
                     &candidate.calibration.force_rmse, detail) ||
        !parseNumber(calibration["torque_rmse"],
                     "robot_profile.ft_compensation_calibration.torque_rmse",
                     &candidate.calibration.torque_rmse, detail) ||
        !parseNumber(
            calibration["condition_number"],
            "robot_profile.ft_compensation_calibration.condition_number",
            &candidate.calibration.condition_number, detail)) {
      return false;
    }
    if (calibration["sample_count"].getType() != XmlValue::TypeInt) {
      return fail(detail,
                  "robot_profile.ft_compensation_calibration.sample_count: "
                  "expected integer");
    }
    const int count = static_cast<int>(calibration["sample_count"]);
    if (count <= 0) {
      return fail(detail,
                  "robot_profile.ft_compensation_calibration.sample_count: "
                  "value must be positive");
    }
    candidate.calibration.sample_count = static_cast<std::size_t>(count);
    if (candidate.calibration.force_rmse < 0.0 ||
        candidate.calibration.torque_rmse < 0.0 ||
        candidate.calibration.condition_number < 0.0) {
      return fail(detail,
                  "robot_profile.ft_compensation_calibration: RMSE must be "
                  "nonnegative and condition_number must be nonnegative");
    }
  }
  if (calibration.hasMember("source") &&
      !parseString(calibration["source"],
                   "robot_profile.ft_compensation_calibration.source",
                   &candidate.calibration.source, detail)) {
    return false;
  }

  *profile = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadFtSensorProfile(const ros::NodeHandle &robot_nh,
                         FtSensorProfile *profile, std::string *detail) {
  return loadProfile(robot_nh, profile, detail, parseFtSensorProfile);
}

FtSensorCompensationLimits defaultFtSensorCompensationLimits() {
  return FtSensorCompensationLimits{};
}

bool validateFtSensorCompensationReadiness(
    const FtSensorProfile &profile, const FtSensorCompensationLimits &limits,
    std::string *detail) {
  const FtSensorCompensationLimits hard = defaultFtSensorCompensationLimits();
  if (limits.min_sample_count < hard.min_sample_count ||
      !std::isfinite(limits.max_condition_number) ||
      !std::isfinite(limits.max_force_rmse) ||
      !std::isfinite(limits.max_torque_rmse) ||
      limits.max_condition_number <= 0.0 || limits.max_force_rmse < 0.0 ||
      limits.max_torque_rmse < 0.0 ||
      limits.max_condition_number > hard.max_condition_number ||
      limits.max_force_rmse > hard.max_force_rmse ||
      limits.max_torque_rmse > hard.max_torque_rmse) {
    return fail(detail,
                "FT compensation limits may only tighten immutable hard "
                "quality bounds");
  }

  const FtSensorCalibrationResult &calibration = profile.calibration;
  const double gravity_norm = profile.gravity_base.norm();
  if (profile.sensor_frame_id.empty() ||
      !validateRotation(profile.rotation_tcp_sensor,
                        "FT compensation rotation_tcp_sensor", detail) ||
      !profile.position_tcp_sensor.allFinite() ||
      !profile.gravity_base.allFinite() || !std::isfinite(gravity_norm) ||
      !(gravity_norm > 0.0)) {
    return fail(detail, "FT compensation mount contains invalid values");
  }
  if (!calibration.approved || !calibration.valid) {
    return fail(detail,
                "FT compensation calibration must be approved and valid");
  }
  if (profile.sensor_id.empty() || calibration.sensor_id.empty() ||
      profile.sensor_id != calibration.sensor_id) {
    return fail(detail,
                "FT compensation sensor_id must be nonempty and exactly match "
                "the mounted physical sensor");
  }
  if (calibration.calibration_version != 1) {
    return fail(detail,
                "FT compensation calibration_version must be exact integer 1");
  }
  if (!std::isfinite(calibration.mass) || !(calibration.mass > 0.0) ||
      !finiteCalibrationVectors(calibration) ||
      !std::isfinite(calibration.force_rmse) ||
      !std::isfinite(calibration.torque_rmse) ||
      !std::isfinite(calibration.condition_number) ||
      calibration.force_rmse < 0.0 || calibration.torque_rmse < 0.0 ||
      calibration.condition_number < 1.0) {
    return fail(detail,
                "FT compensation calibration contains invalid numeric values");
  }
  const double gravity_force_magnitude = calibration.mass * gravity_norm;
  const double center_of_mass_norm = calibration.center_of_mass_tcp.norm();
  const double gravity_torque_magnitude =
      center_of_mass_norm * gravity_force_magnitude;
  if (!std::isfinite(gravity_force_magnitude) ||
      !std::isfinite(center_of_mass_norm) ||
      !std::isfinite(gravity_torque_magnitude)) {
    return fail(detail,
                "FT compensation gravity force or torque magnitude is "
                "nonfinite");
  }
  if (calibration.sample_count <
          static_cast<std::size_t>(limits.min_sample_count) ||
      calibration.condition_number > limits.max_condition_number ||
      calibration.force_rmse > limits.max_force_rmse ||
      calibration.torque_rmse > limits.max_torque_rmse) {
    return fail(detail,
                "FT compensation calibration exceeds approved quality bounds");
  }
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

}  // namespace space_assembly_sensor
