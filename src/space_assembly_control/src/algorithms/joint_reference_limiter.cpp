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
         positiveFinite(config.tracking_error_limit) &&
         std::isfinite(config.freeze_period) && config.freeze_period > 0.0;
}

double clampScalar(double value, double limit, bool *saturated) noexcept {
  const double clamped = std::clamp(value, -limit, limit);
  if (saturated != nullptr && clamped != value) {
    *saturated = true;
  }
  return clamped;
}

} // namespace

JointReferenceLimiter::JointReferenceLimiter(
    const JointReferenceLimiterConfig &config) noexcept
    : config_(config), config_valid_(configValid(config_)) {}

bool JointReferenceLimiter::valid() const noexcept { return config_valid_; }

bool JointReferenceLimiter::reset(
    const math::Vector7d &commanded_position) noexcept {
  if (!config_valid_ || !commanded_position.allFinite() ||
      (commanded_position.array() < config_.position_lower.array()).any() ||
      (commanded_position.array() > config_.position_upper.array()).any()) {
    return false;
  }
  position_ = commanded_position;
  velocity_.setZero();
  acceleration_.setZero();
  initialized_ = true;
  return true;
}

bool JointReferenceLimiter::update(
    const JointReferenceLimiterInput &input,
    JointReferenceLimiterOutput *output) noexcept {
  if (output == nullptr || !initialized_ ||
      !input.measured_position.allFinite() ||
      !input.commanded_position.allFinite() ||
      !input.desired_velocity.allFinite() || !std::isfinite(input.dt)) {
    return false;
  }

  JointReferenceLimiterOutput candidate;
  candidate.position = input.commanded_position;
  candidate.velocity = velocity_;
  candidate.acceleration = acceleration_;
  if (input.dt <= 0.0 || input.dt > config_.freeze_period) {
    candidate.period_frozen = true;
    candidate.position = input.commanded_position;
    candidate.velocity.setZero();
    candidate.acceleration.setZero();
    candidate.jerk.setZero();
    velocity_.setZero();
    acceleration_.setZero();
    *output = candidate;
    return true;
  }

  for (Eigen::Index index = 0; index < input.commanded_position.size();
       ++index) {
    const double error = std::abs(input.commanded_position[index] -
                                  input.measured_position[index]);
    if (error > config_.tracking_error_limit[index]) {
      candidate.tracking_error_limited = true;
    }
  }

  math::Vector7d target_velocity = input.desired_velocity;
  for (Eigen::Index index = 0; index < target_velocity.size(); ++index) {
    target_velocity[index] =
        clampScalar(target_velocity[index], config_.velocity_limit[index],
                    &candidate.velocity_saturated);
  }

  math::Vector7d target_acceleration = (target_velocity - velocity_) / input.dt;
  for (Eigen::Index index = 0; index < target_acceleration.size(); ++index) {
    target_acceleration[index] = clampScalar(target_acceleration[index],
                                             config_.acceleration_limit[index],
                                             &candidate.acceleration_saturated);
  }

  math::Vector7d next_acceleration = target_acceleration;
  math::Vector7d next_velocity = velocity_ + input.dt * next_acceleration;
  for (Eigen::Index index = 0; index < next_velocity.size(); ++index) {
    next_velocity[index] =
        clampScalar(next_velocity[index], config_.velocity_limit[index],
                    &candidate.velocity_saturated);
  }

  math::Vector7d step = input.dt * next_velocity;
  for (Eigen::Index index = 0; index < step.size(); ++index) {
    step[index] = clampScalar(step[index], config_.position_step_limit[index],
                              &candidate.step_saturated);
  }
  math::Vector7d next_position = input.commanded_position + step;
  for (Eigen::Index index = 0; index < next_position.size(); ++index) {
    const double clamped =
        std::clamp(next_position[index], config_.position_lower[index],
                   config_.position_upper[index]);
    if (clamped != next_position[index]) {
      candidate.position_saturated = true;
      next_position[index] = clamped;
      if ((clamped >= config_.position_upper[index] &&
           next_velocity[index] > 0.0) ||
          (clamped <= config_.position_lower[index] &&
           next_velocity[index] < 0.0)) {
        next_velocity[index] = 0.0;
        next_acceleration[index] = 0.0;
      }
    }
  }
  if (!next_position.allFinite() || !next_velocity.allFinite() ||
      !next_acceleration.allFinite()) {
    return false;
  }

  position_ = next_position;
  velocity_ = next_velocity;
  acceleration_ = next_acceleration;
  candidate.position = position_;
  candidate.velocity = velocity_;
  candidate.acceleration = acceleration_;
  candidate.jerk.setZero();
  *output = candidate;
  return true;
}

} // namespace space_assembly_control
