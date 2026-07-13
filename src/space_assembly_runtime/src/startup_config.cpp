#include "space_assembly_runtime/startup_config.h"

// safety.collision 解析实现。

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <sstream>
#include <string>
#include <utility>

namespace space_assembly_runtime {
namespace collision_profile_detail {

using XmlValue = XmlRpc::XmlRpcValue;

constexpr int kCollisionProfileSchemaVersion = 1;
constexpr double kMaxServiceWaitTimeoutSeconds = 60.0;
constexpr std::array<double, 7> kTorqueCaps = {
    20.0, 20.0, 18.0, 18.0, 16.0, 14.0, 12.0};
constexpr std::array<double, 6> kForceCaps = {
    20.0, 20.0, 20.0, 25.0, 25.0, 25.0};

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

bool parseNumber(const XmlValue &value, const std::string &path,
                 double *output, std::string *detail) {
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

bool isAsciiLetter(unsigned char character) {
  return (character >= static_cast<unsigned char>('a') &&
          character <= static_cast<unsigned char>('z')) ||
         (character >= static_cast<unsigned char>('A') &&
          character <= static_cast<unsigned char>('Z'));
}

bool isAsciiDigit(unsigned char character) {
  return character >= static_cast<unsigned char>('0') &&
         character <= static_cast<unsigned char>('9');
}

bool isValidProfileId(const std::string &value) {
  if (value.empty()) {
    return false;
  }
  for (std::size_t index = 0; index < value.size(); ++index) {
    const unsigned char character =
        static_cast<unsigned char>(value[index]);
    if ((index == 0U && !isAsciiLetter(character)) ||
        (index > 0U && !isAsciiLetter(character) &&
         !isAsciiDigit(character) && character != '_')) {
      return false;
    }
  }
  return true;
}

bool isValidAbsoluteServiceName(const std::string &name) {
  if (name.size() < 2 || name.front() != '/') {
    return false;
  }

  bool at_token_start = true;
  for (std::size_t index = 1; index < name.size(); ++index) {
    const unsigned char character =
        static_cast<unsigned char>(name[index]);
    if (character == static_cast<unsigned char>('/')) {
      if (at_token_start) {
        return false;
      }
      at_token_start = true;
      continue;
    }

    if (at_token_start) {
      if (!isAsciiLetter(character) &&
          character != static_cast<unsigned char>('_')) {
        return false;
      }
      at_token_start = false;
    } else if (!isAsciiLetter(character) && !isAsciiDigit(character) &&
               character != static_cast<unsigned char>('_')) {
      return false;
    }
  }
  return !at_token_start;
}

template <std::size_t Size>
bool parseThresholdArray(const XmlValue &value,
                         const std::array<double, Size> &caps,
                         const std::string &path,
                         std::array<double, Size> *output,
                         std::string *detail) {
  if (value.getType() != XmlValue::TypeArray ||
      value.size() != static_cast<int>(Size)) {
    std::ostringstream message;
    message << path << ": expected numeric array length " << Size;
    return fail(detail, message.str());
  }

  std::array<double, Size> candidate{};
  for (std::size_t index = 0; index < Size; ++index) {
    std::ostringstream element_path;
    element_path << path << '[' << index << ']';
    if (!parseNumber(value[static_cast<int>(index)], element_path.str(),
                     &candidate[index], detail)) {
      return false;
    }
    if (!(candidate[index] > 0.0)) {
      return fail(detail, element_path.str() + ": value must be positive");
    }
    if (candidate[index] > caps[index]) {
      std::ostringstream message;
      message << element_path.str() << ": value " << candidate[index]
              << " exceeds immutable approved cap " << caps[index];
      return fail(detail, message.str());
    }
  }
  *output = candidate;
  return true;
}

template <std::size_t Size>
bool validateLowerUpper(const std::array<double, Size> &lower,
                        const std::array<double, Size> &upper,
                        const std::string &lower_path,
                        const std::string &upper_path, std::string *detail) {
  for (std::size_t index = 0; index < Size; ++index) {
    if (lower[index] > upper[index]) {
      std::ostringstream message;
      message << lower_path << '[' << index << "] must be <= " << upper_path
              << '[' << index << ']';
      return fail(detail, message.str());
    }
  }
  return true;
}

}  // namespace collision_profile_detail

bool parseCollisionProfile(const XmlRpc::XmlRpcValue &value,
                           CollisionProfile *profile, std::string *detail) {
  using namespace collision_profile_detail;

  if (profile == nullptr) {
    return fail(detail, "collision profile output: profile pointer is null");
  }

  if (!hasOnlyKeys(
          value,
          {"schema_version",
           "profile_id",
           "profile_version",
           "approved",
           "software_torque_limits",
           "trajectory_error_limits",
           "collision"},
          "safety", detail)) {
    return false;
  }
  for (const char *key : {
           "schema_version",
           "profile_id",
           "profile_version",
           "approved",
           "collision",
       }) {
    if (!requireMember(value, key, "safety", detail)) {
      return false;
    }
  }

  const XmlValue &collision = value["collision"];
  if (!hasOnlyKeys(
          collision,
          {"service",
           "lower_torque_thresholds_acceleration",
           "upper_torque_thresholds_acceleration",
           "lower_torque_thresholds_nominal",
           "upper_torque_thresholds_nominal",
           "lower_force_thresholds_acceleration",
           "upper_force_thresholds_acceleration",
           "lower_force_thresholds_nominal",
           "upper_force_thresholds_nominal"},
          "safety.collision", detail)) {
    return false;
  }
  for (const char *key : {
           "service",
           "lower_torque_thresholds_acceleration",
           "upper_torque_thresholds_acceleration",
           "lower_torque_thresholds_nominal",
           "upper_torque_thresholds_nominal",
           "lower_force_thresholds_acceleration",
           "upper_force_thresholds_acceleration",
           "lower_force_thresholds_nominal",
           "upper_force_thresholds_nominal",
       }) {
    if (!requireMember(collision, key, "safety.collision", detail)) {
      return false;
    }
  }

  CollisionProfile candidate;
  if (value["schema_version"].getType() != XmlValue::TypeInt ||
      static_cast<int>(value["schema_version"]) !=
          kCollisionProfileSchemaVersion) {
    return fail(detail, "collision_profile.schema_version: expected integer 1");
  }
  if (value["profile_id"].getType() != XmlValue::TypeString) {
    return fail(detail, "collision_profile.profile_id: expected string");
  }
  candidate.profile_id = static_cast<std::string>(value["profile_id"]);
  if (!isValidProfileId(candidate.profile_id)) {
    return fail(detail,
                "collision_profile.profile_id: expected identifier matching "
                "[A-Za-z][A-Za-z0-9_]*");
  }
  if (value["profile_version"].getType() != XmlValue::TypeInt) {
    return fail(detail,
                "collision_profile.profile_version: expected positive integer");
  }
  candidate.profile_version = static_cast<int>(value["profile_version"]);
  if (candidate.profile_version <= 0) {
    return fail(detail,
                "collision_profile.profile_version: value must be positive");
  }
  if (value["approved"].getType() != XmlValue::TypeBoolean) {
    return fail(detail, "collision_profile.approved: expected boolean true");
  }
  candidate.approved = static_cast<bool>(value["approved"]);
  if (!candidate.approved) {
    return fail(detail,
                "collision_profile.approved: profile must be approved");
  }

  const XmlValue &service = collision["service"];
  if (!hasOnlyKeys(service, {"name", "wait_timeout"},
                   "collision_profile.service", detail)) {
    return false;
  }
  for (const char *key : {"name", "wait_timeout"}) {
    if (!requireMember(service, key, "collision_profile.service", detail)) {
      return false;
    }
  }
  if (service["name"].getType() != XmlValue::TypeString) {
    return fail(detail, "collision_profile.service.name: expected string");
  }
  candidate.service.name = static_cast<std::string>(service["name"]);
  if (!isValidAbsoluteServiceName(candidate.service.name)) {
    return fail(detail,
                "collision_profile.service.name: expected valid absolute ROS "
                "service name");
  }
  if (!parseNumber(service["wait_timeout"],
                   "collision_profile.service.wait_timeout",
                   &candidate.service.wait_timeout, detail)) {
    return false;
  }
  if (!(candidate.service.wait_timeout > 0.0) ||
      candidate.service.wait_timeout > kMaxServiceWaitTimeoutSeconds) {
    std::ostringstream message;
    message << "collision_profile.service.wait_timeout: value must be in (0, "
            << kMaxServiceWaitTimeoutSeconds << ']';
    return fail(detail, message.str());
  }

  if (!parseThresholdArray(
          collision["lower_torque_thresholds_acceleration"], kTorqueCaps,
          "collision_profile.lower_torque_thresholds_acceleration",
          &candidate.lower_torque_acceleration, detail) ||
      !parseThresholdArray(
          collision["upper_torque_thresholds_acceleration"], kTorqueCaps,
          "collision_profile.upper_torque_thresholds_acceleration",
          &candidate.upper_torque_acceleration, detail) ||
      !parseThresholdArray(
          collision["lower_torque_thresholds_nominal"], kTorqueCaps,
          "collision_profile.lower_torque_thresholds_nominal",
          &candidate.lower_torque_nominal, detail) ||
      !parseThresholdArray(
          collision["upper_torque_thresholds_nominal"], kTorqueCaps,
          "collision_profile.upper_torque_thresholds_nominal",
          &candidate.upper_torque_nominal, detail) ||
      !parseThresholdArray(
          collision["lower_force_thresholds_acceleration"], kForceCaps,
          "collision_profile.lower_force_thresholds_acceleration",
          &candidate.lower_force_acceleration, detail) ||
      !parseThresholdArray(
          collision["upper_force_thresholds_acceleration"], kForceCaps,
          "collision_profile.upper_force_thresholds_acceleration",
          &candidate.upper_force_acceleration, detail) ||
      !parseThresholdArray(
          collision["lower_force_thresholds_nominal"], kForceCaps,
          "collision_profile.lower_force_thresholds_nominal",
          &candidate.lower_force_nominal, detail) ||
      !parseThresholdArray(
          collision["upper_force_thresholds_nominal"], kForceCaps,
          "collision_profile.upper_force_thresholds_nominal",
          &candidate.upper_force_nominal, detail)) {
    return false;
  }

  if (!validateLowerUpper(
          candidate.lower_torque_acceleration,
          candidate.upper_torque_acceleration,
          "collision_profile.lower_torque_thresholds_acceleration",
          "collision_profile.upper_torque_thresholds_acceleration", detail) ||
      !validateLowerUpper(
          candidate.lower_torque_nominal, candidate.upper_torque_nominal,
          "collision_profile.lower_torque_thresholds_nominal",
          "collision_profile.upper_torque_thresholds_nominal", detail) ||
      !validateLowerUpper(
          candidate.lower_force_acceleration,
          candidate.upper_force_acceleration,
          "collision_profile.lower_force_thresholds_acceleration",
          "collision_profile.upper_force_thresholds_acceleration", detail) ||
      !validateLowerUpper(
          candidate.lower_force_nominal, candidate.upper_force_nominal,
          "collision_profile.lower_force_thresholds_nominal",
          "collision_profile.upper_force_thresholds_nominal", detail)) {
    return false;
  }

  *profile = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

}  // namespace space_assembly_runtime
// robot.franka_load 解析实现。

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <sstream>
#include <utility>
#include <vector>

#include <Eigen/Eigenvalues>
#include <space_assembly_common/robot_config.h>

namespace space_assembly_runtime {
namespace franka_bringup_config_detail {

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

bool validateInertia(const Eigen::Matrix3d &inertia, std::string *detail) {
  const double max_abs = inertia.cwiseAbs().maxCoeff();
  const double tolerance = 1.0e-12 + 1.0e-9 * max_abs;
  if ((inertia - inertia.transpose()).cwiseAbs().maxCoeff() > tolerance) {
    return fail(detail,
                "robot_profile.franka_load.inertia_com_ee: matrix must be "
                "symmetric within scale-aware tolerance");
  }

  const Eigen::Matrix3d symmetric = 0.5 * (inertia + inertia.transpose());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(symmetric);
  if (solver.info() != Eigen::Success || !solver.eigenvalues().allFinite()) {
    return fail(detail,
                "robot_profile.franka_load.inertia_com_ee: eigensolve failed");
  }
  const Eigen::Vector3d moments = solver.eigenvalues();
  if (moments.minCoeff() < -tolerance) {
    return fail(detail,
                "robot_profile.franka_load.inertia_com_ee: matrix must be "
                "positive semidefinite");
  }
  if (moments[0] > moments[1] + moments[2] + tolerance ||
      moments[1] > moments[0] + moments[2] + tolerance ||
      moments[2] > moments[0] + moments[1] + tolerance) {
    return fail(detail,
                "robot_profile.franka_load.inertia_com_ee: principal moments "
                "violate rigid-body triangle inequalities");
  }
  return true;
}

}  // namespace franka_bringup_config_detail

FrankaLoadServicePayload
makeFrankaLoadServicePayload(const FrankaLoadConfig &config) {
  FrankaLoadServicePayload payload;
  payload.mass = config.mass;
  payload.center_of_mass = {
      config.center_of_mass_ee[0],
      config.center_of_mass_ee[1],
      config.center_of_mass_ee[2],
  };
  payload.inertia_column_major = {
      config.inertia_com_ee(0, 0), config.inertia_com_ee(1, 0),
      config.inertia_com_ee(2, 0), config.inertia_com_ee(0, 1),
      config.inertia_com_ee(1, 1), config.inertia_com_ee(2, 1),
      config.inertia_com_ee(0, 2), config.inertia_com_ee(1, 2),
      config.inertia_com_ee(2, 2),
  };
  return payload;
}

bool parseFrankaLoadConfig(const XmlRpc::XmlRpcValue &robot_profile,
                           FrankaLoadConfig *config, std::string *detail) {
  using namespace franka_bringup_config_detail;

  if (config == nullptr) {
    return fail(detail, "Franka load output: config pointer is null");
  }

  space_assembly_common::RobotKinematicsProfile envelope;
  std::string envelope_detail;
  if (!space_assembly_common::parseRobotKinematicsProfile(
          robot_profile, &envelope, &envelope_detail)) {
    return fail(detail, envelope_detail);
  }
  if (!robot_profile.hasMember("franka_load")) {
    return fail(detail,
                "robot_profile.franka_load: missing required key");
  }
  const XmlValue &load = robot_profile["franka_load"];
  if (!hasOnlyKeys(load, {"mass", "center_of_mass_ee", "inertia_com_ee"},
                   "robot_profile.franka_load", detail)) {
    return false;
  }
  for (const char *key : {"mass", "center_of_mass_ee", "inertia_com_ee"}) {
    if (!requireMember(load, key, "robot_profile.franka_load", detail)) {
      return false;
    }
  }

  FrankaLoadConfig candidate;
  std::vector<double> center;
  std::vector<double> inertia;
  if (!parseNumber(load["mass"], "robot_profile.franka_load.mass",
                   &candidate.mass, detail) ||
      !parseNumberArray(load["center_of_mass_ee"], 3,
                        "robot_profile.franka_load.center_of_mass_ee", &center,
                        detail) ||
      !parseNumberArray(load["inertia_com_ee"], 9,
                        "robot_profile.franka_load.inertia_com_ee", &inertia,
                        detail)) {
    return false;
  }
  if (!(candidate.mass > 0.0)) {
    return fail(detail,
                "robot_profile.franka_load.mass: value must be positive");
  }
  candidate.center_of_mass_ee = Eigen::Vector3d(center[0], center[1], center[2]);
  for (Eigen::Index row = 0; row < 3; ++row) {
    for (Eigen::Index column = 0; column < 3; ++column) {
      candidate.inertia_com_ee(row, column) =
          inertia[static_cast<std::size_t>(3 * row + column)];
    }
  }
  if (!validateInertia(candidate.inertia_com_ee, detail)) {
    return false;
  }
  const Eigen::Matrix3d canonical_inertia =
      0.5 * (candidate.inertia_com_ee + candidate.inertia_com_ee.transpose());
  candidate.inertia_com_ee = canonical_inertia;

  *config = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

}  // namespace space_assembly_runtime
