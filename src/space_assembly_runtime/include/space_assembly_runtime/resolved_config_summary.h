#pragma once

#include <array>
#include <cstddef>
#include <string>

namespace space_assembly_runtime {

struct ResolvedConfigSummaryInput {
  std::string robot_profile_id;
  std::string robot_config_namespace;
  std::string controller_profile_id;
  std::string controller_config_namespace;
  std::string controller_algorithm;
  std::string compliance_frame;
  std::string collision_profile_id;
  int collision_profile_version = 0;
  bool collision_profile_approved = false;
  std::string collision_config_namespace;

  std::string tcp_frame_id;
  std::array<double, 16> tcp_transform{};

  std::array<double, 7> soft_absolute_torque_limits{};
  std::array<double, 7> hard_absolute_torque_limits{};
  std::array<double, 7> soft_torque_rate_limits{};
  std::array<double, 7> hard_torque_rate_limits{};

  std::string trajectory_profile_id;
  std::string trajectory_catalog_id;
  std::string trajectory_config_namespace;

  std::string ft_calibration_id;
  bool ft_calibration_valid = false;
  bool ft_calibration_approved = false;
  std::size_t ft_calibration_sample_count = 0;
  double ft_force_rmse = 0.0;
  double ft_torque_rmse = 0.0;
  double ft_condition_number = 0.0;

  std::string interface_namespace;
};

// Produces a fixed, line-oriented startup diagnostic. On failure, output is
// left unchanged and detail (when non-null) describes the rejected field.
bool buildResolvedConfigSummary(const ResolvedConfigSummaryInput &input,
                                std::string *output, std::string *detail);

}  // namespace space_assembly_runtime
