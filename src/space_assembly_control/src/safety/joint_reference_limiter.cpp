#include "space_assembly_control/joint_reference_limiter.h"

#include <algorithm>
#include <cmath>

namespace space_assembly_control {
namespace {

bool positiveFinite(const math::Vector7d &value) noexcept {
  return value.allFinite() && (value.array() > 0.0).all();
}

bool configValid(const JointReferenceLimiterConfig &config) noexcept {
  return config.position_lower.allFinite() &&
         config.position_upper.allFinite() &&
         (config.position_lower.array() < config.position_upper.array())
             .all() &&
         positiveFinite(config.velocity_limit) &&
         positiveFinite(config.acceleration_limit) &&
         positiveFinite(config.position_step_limit) &&
         positiveFinite(config.tracking_error_limit);
}

double clampScalar(double value, double limit) noexcept {
  return std::clamp(value, -limit, limit);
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
  velocity_.setZero();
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
  candidate.position = position_;
  math::Vector7d target_velocity = input.desired_velocity;
  for (Eigen::Index index = 0; index < target_velocity.size(); ++index) {
    target_velocity[index] =
        clampScalar(target_velocity[index], config_.velocity_limit[index]);
  }

  math::Vector7d target_acceleration = (target_velocity - velocity_) / input.dt;
  for (Eigen::Index index = 0; index < target_acceleration.size(); ++index) {
    target_acceleration[index] =
        clampScalar(target_acceleration[index],
                    config_.acceleration_limit[index]);
  }

  math::Vector7d next_velocity = velocity_ + input.dt * target_acceleration;
  for (Eigen::Index index = 0; index < next_velocity.size(); ++index) {
    next_velocity[index] =
        clampScalar(next_velocity[index], config_.velocity_limit[index]);
  }

  math::Vector7d step = input.dt * next_velocity;
  for (Eigen::Index index = 0; index < step.size(); ++index) {
    const double clamped_step =
        clampScalar(step[index], config_.position_step_limit[index]);
    if (clamped_step != step[index]) {
      next_velocity[index] = clamped_step / input.dt;
      step[index] = clamped_step;
    }
  }
  math::Vector7d next_position = position_ + step;
  for (Eigen::Index index = 0; index < next_position.size(); ++index) {
    const double clamped =
        std::clamp(next_position[index], config_.position_lower[index],
                   config_.position_upper[index]);
    if (clamped != next_position[index]) {
      next_position[index] = clamped;
      if ((clamped >= config_.position_upper[index] &&
           next_velocity[index] > 0.0) ||
          (clamped <= config_.position_lower[index] &&
           next_velocity[index] < 0.0)) {
        next_velocity[index] = 0.0;
      }
    }
  }
  if (!next_position.allFinite() || !next_velocity.allFinite()) {
    return false;
  }

  position_ = next_position;
  velocity_ = next_velocity;
  candidate.position = position_;
  *output = candidate;
  return true;
}

} // namespace space_assembly_control
