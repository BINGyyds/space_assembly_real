#include "space_assembly_runtime/collision_profile.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <sstream>
#include <string>
#include <utility>

namespace space_assembly_runtime {
namespace {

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

}  // namespace

bool parseCollisionProfile(const XmlRpc::XmlRpcValue &value,
                           CollisionProfile *profile, std::string *detail) {
  if (profile == nullptr) {
    return fail(detail, "collision profile output: profile pointer is null");
  }

  if (!hasOnlyKeys(
          value,
          {"schema_version",
           "profile_id",
           "profile_version",
           "approved",
           "service",
           "lower_torque_thresholds_acceleration",
           "upper_torque_thresholds_acceleration",
           "lower_torque_thresholds_nominal",
           "upper_torque_thresholds_nominal",
           "lower_force_thresholds_acceleration",
           "upper_force_thresholds_acceleration",
           "lower_force_thresholds_nominal",
           "upper_force_thresholds_nominal"},
          "collision_profile", detail)) {
    return false;
  }
  for (const char *key : {
           "schema_version",
           "profile_id",
           "profile_version",
           "approved",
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
    if (!requireMember(value, key, "collision_profile", detail)) {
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

  const XmlValue &service = value["service"];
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
          value["lower_torque_thresholds_acceleration"], kTorqueCaps,
          "collision_profile.lower_torque_thresholds_acceleration",
          &candidate.lower_torque_acceleration, detail) ||
      !parseThresholdArray(
          value["upper_torque_thresholds_acceleration"], kTorqueCaps,
          "collision_profile.upper_torque_thresholds_acceleration",
          &candidate.upper_torque_acceleration, detail) ||
      !parseThresholdArray(
          value["lower_torque_thresholds_nominal"], kTorqueCaps,
          "collision_profile.lower_torque_thresholds_nominal",
          &candidate.lower_torque_nominal, detail) ||
      !parseThresholdArray(
          value["upper_torque_thresholds_nominal"], kTorqueCaps,
          "collision_profile.upper_torque_thresholds_nominal",
          &candidate.upper_torque_nominal, detail) ||
      !parseThresholdArray(
          value["lower_force_thresholds_acceleration"], kForceCaps,
          "collision_profile.lower_force_thresholds_acceleration",
          &candidate.lower_force_acceleration, detail) ||
      !parseThresholdArray(
          value["upper_force_thresholds_acceleration"], kForceCaps,
          "collision_profile.upper_force_thresholds_acceleration",
          &candidate.upper_force_acceleration, detail) ||
      !parseThresholdArray(
          value["lower_force_thresholds_nominal"], kForceCaps,
          "collision_profile.lower_force_thresholds_nominal",
          &candidate.lower_force_nominal, detail) ||
      !parseThresholdArray(
          value["upper_force_thresholds_nominal"], kForceCaps,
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
