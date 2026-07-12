#include "space_assembly_common/robot_profile.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <set>
#include <sstream>
#include <utility>

#include <ros/node_handle.h>

namespace space_assembly_common {
namespace {

using XmlValue = XmlRpc::XmlRpcValue;

constexpr std::size_t kJointCount = 7;

bool fail(std::string *detail, const std::string &message) {
  if (detail != nullptr) {
    *detail = message;
  }
  return false;
}

bool hasOnlyKnownRootKeys(const XmlValue &value, std::string *detail) {
  const std::initializer_list<const char *> allowed = {
      "schema_version",
      "profile_name",
      "arm_id",
      "base_frame_id",
      "ee_frame_id",
      "joint_names",
      "home_joint_position",
      "tcp",
      // These sibling sections are owned and validated by later readers.
      "sensor_extrinsics",
      "gravity",
      "franka_load",
      "ft_compensation_calibration",
      "software_torque_limits",
  };
  for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
    const bool recognized =
        std::any_of(allowed.begin(), allowed.end(), [&](const char *key) {
          return iterator->first == key;
        });
    if (!recognized) {
      return fail(detail,
                  "robot_profile." + iterator->first + ": unknown key");
    }
  }
  return true;
}

bool requireMember(const XmlValue &value, const std::string &key,
                   std::string *detail) {
  if (!value.hasMember(key)) {
    return fail(detail,
                "robot_profile." + key + ": missing required key");
  }
  return true;
}

bool parseNonEmptyString(const XmlValue &value, const std::string &path,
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

bool parseHomeJointPosition(const XmlValue &value, JointVector7d *output,
                            std::string *detail) {
  if (value.getType() != XmlValue::TypeArray) {
    return fail(detail,
                "robot_profile.home_joint_position: expected numeric array");
  }
  if (value.size() != static_cast<int>(kJointCount)) {
    return fail(detail,
                "robot_profile.home_joint_position: expected array length 7");
  }

  JointVector7d candidate;
  for (int index = 0; index < static_cast<int>(kJointCount); ++index) {
    std::ostringstream path;
    path << "robot_profile.home_joint_position[" << index << ']';
    if (!parseNumber(value[index], path.str(), &candidate[index], detail)) {
      return false;
    }
  }
  *output = candidate;
  return true;
}

bool parseJointNames(const XmlValue &root, const std::string &arm_id,
                     std::array<std::string, kJointCount> *output,
                     std::string *detail) {
  std::array<std::string, kJointCount> candidate{};
  if (!root.hasMember("joint_names")) {
    for (std::size_t index = 0; index < kJointCount; ++index) {
      candidate[index] = arm_id + "_joint" + std::to_string(index + 1);
    }
    *output = std::move(candidate);
    return true;
  }

  const XmlValue &value = root["joint_names"];
  if (value.getType() != XmlValue::TypeArray) {
    return fail(detail, "robot_profile.joint_names: expected string array");
  }
  if (value.size() != static_cast<int>(kJointCount)) {
    return fail(detail,
                "robot_profile.joint_names: expected array length 7");
  }

  std::set<std::string> unique_names;
  for (int index = 0; index < static_cast<int>(kJointCount); ++index) {
    std::ostringstream path;
    path << "robot_profile.joint_names[" << index << ']';
    if (!parseNonEmptyString(value[index], path.str(),
                             &candidate[static_cast<std::size_t>(index)],
                             detail)) {
      return false;
    }
    if (!unique_names.insert(candidate[static_cast<std::size_t>(index)]).second) {
      return fail(detail, path.str() + ": joint name must be unique");
    }
  }

  *output = std::move(candidate);
  return true;
}

bool isAsciiLetter(const unsigned char character) {
  return (character >= 'A' && character <= 'Z') ||
         (character >= 'a' && character <= 'z');
}

bool isAsciiDigit(const unsigned char character) {
  return character >= '0' && character <= '9';
}

}  // namespace

bool validateAbsoluteRobotConfigNamespace(const std::string &value,
                                          std::string *detail) {
  if (value.size() <= 1 || value.front() != '/' || value.back() == '/') {
    return fail(detail,
                "namespace must be absolute, non-root, and have no trailing "
                "slash");
  }

  std::size_t segment_begin = 1;
  while (segment_begin < value.size()) {
    const std::size_t separator = value.find('/', segment_begin);
    const std::size_t segment_end =
        separator == std::string::npos ? value.size() : separator;
    if (segment_end == segment_begin) {
      return fail(detail, "namespace must not contain an empty segment");
    }

    const auto first =
        static_cast<unsigned char>(value[static_cast<std::size_t>(segment_begin)]);
    if (!isAsciiLetter(first)) {
      return fail(detail,
                  "every namespace segment must start with an ASCII letter");
    }
    for (std::size_t index = segment_begin + 1; index < segment_end; ++index) {
      const auto character = static_cast<unsigned char>(value[index]);
      if (!isAsciiLetter(character) && !isAsciiDigit(character) &&
          character != '_') {
        return fail(detail,
                    "namespace segments may contain only ASCII letters, "
                    "digits, and underscores");
      }
    }

    if (separator == std::string::npos) {
      break;
    }
    segment_begin = separator + 1;
  }

  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool parseRobotKinematicsProfile(const XmlRpc::XmlRpcValue &value,
                                 RobotKinematicsProfile *profile,
                                 std::string *detail) {
  if (profile == nullptr) {
    return fail(detail, "robot_profile output: profile pointer is null");
  }
  if (value.getType() != XmlValue::TypeStruct) {
    return fail(detail, "robot_profile: expected struct");
  }
  if (!hasOnlyKnownRootKeys(value, detail)) {
    return false;
  }
  for (const char *key : {"schema_version", "profile_name", "arm_id",
                          "base_frame_id", "ee_frame_id",
                          "home_joint_position", "tcp"}) {
    if (!requireMember(value, key, detail)) {
      return false;
    }
  }

  const XmlValue &schema_value = value["schema_version"];
  if (schema_value.getType() != XmlValue::TypeInt ||
      static_cast<int>(schema_value) != 1) {
    return fail(detail,
                "robot_profile.schema_version: expected exact integer 1");
  }

  RobotKinematicsProfile candidate;
  candidate.schema_version = 1;
  if (!parseNonEmptyString(value["profile_name"],
                           "robot_profile.profile_name",
                           &candidate.profile_name, detail) ||
      !parseNonEmptyString(value["arm_id"], "robot_profile.arm_id",
                           &candidate.arm_id, detail) ||
      !parseNonEmptyString(value["base_frame_id"],
                           "robot_profile.base_frame_id",
                           &candidate.base_frame_id, detail) ||
      !parseNonEmptyString(value["ee_frame_id"],
                           "robot_profile.ee_frame_id",
                           &candidate.ee_frame_id, detail)) {
    return false;
  }
  if (candidate.base_frame_id.front() == '/') {
    return fail(detail,
                "robot_profile.base_frame_id: TF frame must not start with '/'");
  }
  if (candidate.ee_frame_id.front() == '/') {
    return fail(detail,
                "robot_profile.ee_frame_id: TF frame must not start with '/'");
  }

  if (!parseJointNames(value, candidate.arm_id, &candidate.joint_names,
                       detail) ||
      !parseHomeJointPosition(value["home_joint_position"],
                              &candidate.home_joint_position, detail)) {
    return false;
  }

  std::string tcp_detail;
  if (!tcp_frame::parseRequiredTcpFrameParameters(value["tcp"], &candidate.tcp,
                                                   &tcp_detail)) {
    return fail(detail, "robot_profile." + tcp_detail);
  }
  if (candidate.base_frame_id == candidate.ee_frame_id ||
      candidate.base_frame_id == candidate.tcp.frame_id ||
      candidate.ee_frame_id == candidate.tcp.frame_id) {
    return fail(detail,
                "robot_profile frames: base_frame_id, ee_frame_id and "
                "tcp_frame_id must be pairwise distinct");
  }

  *profile = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

bool loadRobotKinematicsProfile(const ros::NodeHandle &absolute_profile_nh,
                                RobotKinematicsProfile *profile,
                                std::string *detail) {
  const std::string profile_namespace = absolute_profile_nh.getNamespace();
  const std::string context =
      "robot profile namespace '" + profile_namespace + "': ";
  if (profile == nullptr) {
    return fail(detail, context + "output profile pointer is null");
  }

  std::string namespace_detail;
  if (!validateAbsoluteRobotConfigNamespace(profile_namespace,
                                            &namespace_detail)) {
    return fail(detail, context + namespace_detail);
  }

  XmlValue value;
  if (!absolute_profile_nh.getParam("", value)) {
    return fail(detail, context + "namespace root is missing");
  }

  RobotKinematicsProfile candidate;
  std::string parse_detail;
  if (!parseRobotKinematicsProfile(value, &candidate, &parse_detail)) {
    return fail(detail, context + parse_detail);
  }

  const std::size_t leaf_separator = profile_namespace.find_last_of('/');
  const std::string selected_profile_name =
      profile_namespace.substr(leaf_separator + 1);
  if (candidate.profile_name != selected_profile_name) {
    return fail(detail, context + "profile_name '" + candidate.profile_name +
                            "' does not match namespace leaf '" +
                            selected_profile_name + "'");
  }

  *profile = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

}  // namespace space_assembly_common
