#include "space_assembly_control/joint_reference_limiter.h"

#include <algorithm>
#include <cmath>

namespace space_assembly_control {
namespace {

bool configValid(const JointReferenceLimiterConfig &config) noexcept {
  return config.position_lower.allFinite() &&
         config.position_upper.allFinite() &&
         (config.position_lower.array() < config.position_upper.array())
             .all();
}

} // namespace

JointReferenceLimiter::JointReferenceLimiter(
    const JointReferenceLimiterConfig &config) noexcept
    : config_(config), config_valid_(configValid(config_)) {}

bool JointReferenceLimiter::valid() const noexcept { return config_valid_; }

bool JointReferenceLimiter::reset(
    const math::Vector7d &initial_position) noexcept {
  if (!config_valid_ || !initial_position.allFinite() ||
      (initial_position.array() < config_.position_lower.array()).any() ||
      (initial_position.array() > config_.position_upper.array()).any()) {
    return false;
  }
  position_ = initial_position;
  initialized_ = true;
  return true;
}

bool JointReferenceLimiter::update(
    const JointReferenceLimiterInput &input,
    JointReferenceLimiterOutput *output) noexcept {
  if (output == nullptr || !initialized_ ||
      !input.desired_velocity.allFinite() || !std::isfinite(input.dt) ||
      input.dt <= 0.0) {
    return false;
  }

  JointReferenceLimiterOutput candidate;
  math::Vector7d next_position =
      position_ + input.dt * input.desired_velocity;
  for (Eigen::Index index = 0; index < next_position.size(); ++index) {
    next_position[index] =
        std::max(config_.position_lower[index],
                 std::min(config_.position_upper[index], next_position[index]));
  }
  if (!next_position.allFinite()) {
    return false;
  }

  position_ = next_position;
  candidate.position = position_;
  *output = candidate;
  return true;
}

} // namespace space_assembly_control
