#pragma once

#include <array>
#include <string>

#include <xmlrpcpp/XmlRpcValue.h>

namespace space_assembly_runtime {

struct CollisionServiceConfig {
  std::string name;
  double wait_timeout = 0.0;
};

struct CollisionProfile {
  std::string profile_id;
  int profile_version = 0;
  bool approved = false;
  CollisionServiceConfig service;

  std::array<double, 7> lower_torque_acceleration{};
  std::array<double, 7> upper_torque_acceleration{};
  std::array<double, 7> lower_torque_nominal{};
  std::array<double, 7> upper_torque_nominal{};
  std::array<double, 6> lower_force_acceleration{};
  std::array<double, 6> upper_force_acceleration{};
  std::array<double, 6> lower_force_nominal{};
  std::array<double, 6> upper_force_nominal{};
};

// Parses the direct contents of a versioned collision-profile namespace.
// On failure, profile is left unchanged and detail (when non-null) explains
// the first rejected field.
bool parseCollisionProfile(const XmlRpc::XmlRpcValue &value,
                           CollisionProfile *profile, std::string *detail);

}  // namespace space_assembly_runtime
