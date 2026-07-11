#include "space_assembly_control/torque_safety_guard.h"

#include <algorithm>
#include <cmath>

namespace space_assembly_control {

const TorqueSafetyHardLimits &approvedTorqueSafetyHardLimits() noexcept {
  static const TorqueSafetyHardLimits limits{
      (math::Vector7d() << 87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0)
          .finished(),
      math::Vector7d::Constant(1000.0)};
  return limits;
}

namespace {

constexpr double kApprovedMaxPeriod = 0.005;
constexpr double kApprovedRatePeriodCap = 0.002;

bool vectorAllFinite(const math::Vector7d &values) {
  for (Eigen::Index index = 0; index < values.size(); ++index) {
    if (!std::isfinite(values[index])) {
      return false;
    }
  }
  return true;
}

bool limitsAreValid(const TorqueSafetyLimits &limits) {
  const auto &hard = approvedTorqueSafetyHardLimits();
  for (Eigen::Index index = 0; index < limits.absolute.size(); ++index) {
    if (!std::isfinite(limits.absolute[index]) ||
        limits.absolute[index] <= 0.0 ||
        limits.absolute[index] > hard.absolute[index] ||
        !std::isfinite(limits.rate[index]) || limits.rate[index] <= 0.0 ||
        limits.rate[index] > hard.rate[index]) {
      return false;
    }
  }
  if (!std::isfinite(limits.max_period) || limits.max_period <= 0.0 ||
      limits.max_period > kApprovedMaxPeriod) {
    return false;
  }
  return std::isfinite(limits.rate_period_cap) &&
         limits.rate_period_cap > 0.0 &&
         limits.rate_period_cap <= limits.max_period &&
         limits.rate_period_cap <= kApprovedRatePeriodCap;
}

}  // namespace

TorqueSafetyGuard::TorqueSafetyGuard(const TorqueSafetyLimits &limits)
    : limits_(limits), configuration_valid_(limitsAreValid(limits_)) {}

bool TorqueSafetyGuard::valid() const noexcept {
  return configuration_valid_;
}

bool TorqueSafetyGuard::initialize(const math::Vector7d &handoff_torque) {
  trusted_ = false;
  trusted_command_.setZero();
  discardNormalPreview();
  if (!configuration_valid_ || !vectorAllFinite(handoff_torque)) {
    return false;
  }

  const auto &hard = approvedTorqueSafetyHardLimits();
  for (Eigen::Index index = 0; index < handoff_torque.size(); ++index) {
    if (std::abs(handoff_torque[index]) > hard.absolute[index]) {
      return false;
    }
  }

  trusted_command_ = handoff_torque;
  trusted_ = true;
  return true;
}

TorqueSafetyResult TorqueSafetyGuard::previewNormal(
    const math::Vector7d &desired_torque, double steady_dt) noexcept {
  discardNormalPreview();
  if (!configuration_valid_) {
    return resultWithStatus(TorqueSafetyStatus::kInvalidConfiguration);
  }
  if (!vectorAllFinite(desired_torque)) {
    return resultWithStatus(TorqueSafetyStatus::kInvalidInput);
  }
  if (!trusted_) {
    return resultWithStatus(TorqueSafetyStatus::kUninitialized);
  }
  if (!std::isfinite(steady_dt) || steady_dt <= 0.0 ||
      steady_dt > limits_.max_period) {
    return resultWithStatus(TorqueSafetyStatus::kInvalidPeriod);
  }

  const auto &hard = approvedTorqueSafetyHardLimits();
  const double rate_period = std::min(steady_dt, limits_.rate_period_cap);
  math::Vector7d lower;
  math::Vector7d upper;
  math::Vector7d absolute_lower;
  math::Vector7d absolute_upper;
  math::Vector7d slew_lower;
  math::Vector7d slew_upper;
  for (Eigen::Index index = 0; index < desired_torque.size(); ++index) {
    absolute_lower[index] =
        std::max(-limits_.absolute[index], -hard.absolute[index]);
    absolute_upper[index] =
        std::min(limits_.absolute[index], hard.absolute[index]);
    const double max_delta = limits_.rate[index] * rate_period;
    slew_lower[index] = trusted_command_[index] - max_delta;
    slew_upper[index] = trusted_command_[index] + max_delta;
    lower[index] = std::max(absolute_lower[index], slew_lower[index]);
    upper[index] = std::min(absolute_upper[index], slew_upper[index]);
    if (lower[index] > upper[index]) {
      return resultWithStatus(TorqueSafetyStatus::kEmptyInterval);
    }
  }

  TorqueSafetyResult result;
  result.status = TorqueSafetyStatus::kOk;
  for (Eigen::Index index = 0; index < desired_torque.size(); ++index) {
    const double absolute_limited =
        std::max(absolute_lower[index],
                 std::min(absolute_upper[index], desired_torque[index]));
    if (absolute_limited != desired_torque[index]) {
      result.absolute_saturated = true;
    }
    if (absolute_limited < slew_lower[index] ||
        absolute_limited > slew_upper[index]) {
      result.rate_saturated = true;
    }
    result.command[index] =
        std::max(lower[index], std::min(upper[index], absolute_limited));
  }
  pending_command_ = result.command;
  pending_preview_ = true;
  return result;
}

bool TorqueSafetyGuard::commitNormalPreview() noexcept {
  if (!pending_preview_) {
    return false;
  }
  trusted_command_ = pending_command_;
  pending_preview_ = false;
  pending_command_.setZero();
  return true;
}

void TorqueSafetyGuard::discardNormalPreview() noexcept {
  pending_preview_ = false;
  pending_command_.setZero();
}

TorqueSafetyResult TorqueSafetyGuard::applyNormal(
    const math::Vector7d &desired_torque, double steady_dt) noexcept {
  TorqueSafetyResult result = previewNormal(desired_torque, steady_dt);
  if (result.status == TorqueSafetyStatus::kOk) {
    commitNormalPreview();
  }
  return result;
}

TorqueSafetyResult
TorqueSafetyGuard::applyEmergencyZero(double steady_dt) noexcept {
  discardNormalPreview();
  if (!configuration_valid_) {
    return resultWithStatus(TorqueSafetyStatus::kInvalidConfiguration);
  }
  if (!trusted_) {
    return resultWithStatus(TorqueSafetyStatus::kUninitialized);
  }
  if (!std::isfinite(steady_dt) || steady_dt <= 0.0) {
    return resultWithStatus(TorqueSafetyStatus::kInvalidPeriod);
  }

  const auto &hard = approvedTorqueSafetyHardLimits();
  const double rate_period = std::min(steady_dt, kApprovedRatePeriodCap);
  TorqueSafetyResult result;
  result.status = TorqueSafetyStatus::kOk;
  for (Eigen::Index index = 0; index < trusted_command_.size(); ++index) {
    const double previous = trusted_command_[index];
    const double max_delta = hard.rate[index] * rate_period;
    double next = previous;
    if (previous > 0.0) {
      next = std::max(0.0, previous - max_delta);
    } else if (previous < 0.0) {
      next = std::min(0.0, previous + max_delta);
    }
    result.command[index] =
        std::max(-hard.absolute[index], std::min(hard.absolute[index], next));
    if (result.command[index] != 0.0) {
      result.rate_saturated = true;
    }
  }
  trusted_command_ = result.command;
  return result;
}

TorqueSafetyResult TorqueSafetyGuard::resultWithStatus(
    TorqueSafetyStatus status) const noexcept {
  TorqueSafetyResult result;
  result.status = status;
  if (trusted_) {
    result.command = trusted_command_;
  }
  return result;
}

}  // namespace space_assembly_control
