#include "space_assembly_runtime/franka_bringup_config.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <sstream>
#include <utility>
#include <vector>

#include <Eigen/Eigenvalues>
#include <ros/node_handle.h>
#include <space_assembly_common/robot_profile.h>

namespace space_assembly_runtime {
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

bool namespaceMatchesProfile(const ros::NodeHandle &robot_nh,
                             const XmlValue &root, std::string *detail) {
  const std::string profile_namespace = robot_nh.getNamespace();
  std::string namespace_detail;
  if (!space_assembly_common::validateAbsoluteRobotConfigNamespace(
          profile_namespace, &namespace_detail)) {
    return fail(detail, "robot profile namespace '" + profile_namespace +
                            "': " + namespace_detail);
  }
  const std::size_t separator = profile_namespace.find_last_of('/');
  const std::string leaf = profile_namespace.substr(separator + 1);
  const std::string profile_name = static_cast<std::string>(root["profile_name"]);
  if (leaf != profile_name) {
    return fail(detail, "robot profile namespace '" + profile_namespace +
                            "': profile_name '" + profile_name +
                            "' does not match namespace leaf '" + leaf + "'");
  }
  return true;
}

}  // namespace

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

bool loadFrankaLoadConfig(const ros::NodeHandle &robot_nh,
                          FrankaLoadConfig *config, std::string *detail) {
  if (config == nullptr) {
    return fail(detail, "Franka load output: config pointer is null");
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
  FrankaLoadConfig candidate;
  std::string parse_detail;
  if (!parseFrankaLoadConfig(root, &candidate, &parse_detail)) {
    return fail(detail, "robot profile namespace '" + profile_namespace +
                            "': " + parse_detail);
  }
  if (!namespaceMatchesProfile(robot_nh, root, detail)) {
    return false;
  }
  *config = std::move(candidate);
  if (detail != nullptr) {
    detail->clear();
  }
  return true;
}

}  // namespace space_assembly_runtime
