#include "space_assembly_estimation/wrench_reference.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace space_assembly_estimation {
namespace {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;

template <typename Derived>
bool finiteNonnegative(const Eigen::MatrixBase<Derived> &value) {
  return value.allFinite() && (value.array() >= 0.0).all();
}

double quinticBlend(double normalized_time) {
  const double s = std::clamp(normalized_time, 0.0, 1.0);
  const double s_squared = s * s;
  const double s_cubed = s_squared * s;
  return 10.0 * s_cubed - 15.0 * s_cubed * s + 6.0 * s_cubed * s_squared;
}

} // namespace

WrenchReferenceGenerator::WrenchReferenceGenerator(WrenchReferenceConfig config)
    : config_(std::move(config)) {
  if (!finiteNonnegative(config_.force_velocity_gain) ||
      !finiteNonnegative(config_.moment_velocity_gain) ||
      !std::isfinite(config_.force_sign) || config_.force_sign == 0.0 ||
      !std::isfinite(config_.moment_sign) || config_.moment_sign == 0.0 ||
      !finiteNonnegative(config_.wrench_deadzone) ||
      !finiteNonnegative(config_.wrench_limit) ||
      !finiteNonnegative(config_.max_lateral_speed) ||
      !finiteNonnegative(config_.max_angular_speed) ||
      !finiteNonnegative(config_.max_lateral_offset) ||
      !finiteNonnegative(config_.max_angular_offset) ||
      !std::isfinite(config_.target_axial_force) ||
      !std::isfinite(config_.axial_force_activation_duration) ||
      config_.axial_force_activation_duration <= 0.0 ||
      !std::isfinite(config_.axial_force_hold_duration) ||
      config_.axial_force_hold_duration < 0.0 ||
      !std::isfinite(config_.axial_force_velocity_gain) ||
      config_.axial_force_velocity_gain < 0.0 ||
      !std::isfinite(config_.axial_force_deadzone) ||
      config_.axial_force_deadzone < 0.0 ||
      !std::isfinite(config_.axial_force_limit) ||
      config_.axial_force_limit <= 0.0 ||
      !std::isfinite(config_.max_axial_speed) ||
      config_.max_axial_speed <= 0.0 ||
      !std::isfinite(config_.max_axial_offset) ||
      config_.max_axial_offset <= 0.0 ||
      !std::isfinite(config_.motion_duration) ||
      config_.motion_duration <= 0.0 ||
      !std::isfinite(config_.capture_duration) ||
      config_.capture_duration < config_.motion_duration) {
    throw std::runtime_error("wrench reference config is invalid");
  }
}

void WrenchReferenceGenerator::reset(
    const Eigen::Matrix4d &transform_base_female,
    const Eigen::Matrix4d &transform_base_reference_male,
    const Eigen::Matrix4d &transform_female_goal_male) {
  if (!transform_base_female.allFinite() ||
      !transform_base_reference_male.allFinite() ||
      !transform_female_goal_male.allFinite()) {
    throw std::runtime_error("wrench reference reset transforms are invalid");
  }
  transform_base_female_ = transform_base_female;
  transform_female_start_male_ =
      transform_base_female_.inverse() * transform_base_reference_male;
  transform_female_reference_male_ = transform_female_start_male_;
  transform_female_goal_male_ = transform_female_goal_male;
  wrench_lateral_offset_female_.setZero();
  wrench_axial_offset_female_ = 0.0;
  frozen_nominal_axial_female_ = 0.0;
  axial_force_at_contact_ = 0.0;
  wrench_rotation_offset_.setIdentity();
  motion_elapsed_ = 0.0;
  capture_elapsed_ = 0.0;
  axial_contact_established_ = false;
  initialized_ = true;
}

WrenchReferenceSample WrenchReferenceGenerator::update(
    double wrench_integration_dt, double motion_elapsed,
    const lie::Vector6d &wrench_reference_male, bool wrench_valid,
    bool axial_contact_established, double axial_contact_elapsed) {
  if (!initialized_) {
    throw std::runtime_error("wrench reference generator is not initialized");
  }
  if (!std::isfinite(wrench_integration_dt) || wrench_integration_dt < 0.0 ||
      !std::isfinite(motion_elapsed) || motion_elapsed < 0.0 ||
      !wrench_reference_male.allFinite() ||
      !std::isfinite(axial_contact_elapsed) || axial_contact_elapsed < 0.0) {
    throw std::runtime_error("wrench reference update input is invalid");
  }

  if (capture_elapsed_ >= config_.capture_duration) {
    WrenchReferenceSample held;
    held.transform_base_reference_male = transform_base_female_ * transform_female_reference_male_;
    held.motion_finished = true;
    return held;
  }
  wrench_integration_dt = std::min(wrench_integration_dt,
      std::max(0.0, config_.capture_duration - capture_elapsed_));
  capture_elapsed_ = std::clamp(motion_elapsed, 0.0, config_.capture_duration);

  if (axial_contact_established && !axial_contact_established_) {
    if (!wrench_valid) {
      throw std::runtime_error(
          "axial contact cannot be established without a valid wrench");
    }
    axial_contact_established_ = true;
    frozen_nominal_axial_female_ = transform_female_reference_male_(2, 3);
    axial_force_at_contact_ = wrench_reference_male.z();
    wrench_axial_offset_female_ = 0.0;
  }

  lie::Vector6d residual = wrench_valid ? processWrench(wrench_reference_male)
                                        : lie::Vector6d::Zero();
  residual.z() = 0.0;
  if (wrench_valid && axial_contact_established_) {
    const double force_blend = quinticBlend(
        axial_contact_elapsed / config_.axial_force_activation_duration);
    const double ramped_target_axial_force =
        axial_force_at_contact_ +
        force_blend * (config_.target_axial_force - axial_force_at_contact_);
    const double axial_error =
        ramped_target_axial_force - wrench_reference_male.z();
    const double deadzoned_axial_error = std::copysign(
        std::max(0.0, std::abs(axial_error) - config_.axial_force_deadzone),
        axial_error);
    residual.z() = std::clamp(deadzoned_axial_error, -config_.axial_force_limit,
                              config_.axial_force_limit);
  }
  Eigen::Vector2d lateral_velocity_body =
      config_.force_sign *
      config_.force_velocity_gain.cwiseProduct(residual.head<2>());
  lateral_velocity_body =
      lateral_velocity_body.cwiseMax(-config_.max_lateral_speed)
          .cwiseMin(config_.max_lateral_speed);
  Eigen::Vector3d angular_velocity_body =
      config_.moment_sign *
      config_.moment_velocity_gain.cwiseProduct(residual.tail<3>());
  angular_velocity_body =
      angular_velocity_body.cwiseMax(-config_.max_angular_speed)
          .cwiseMin(config_.max_angular_speed);
  const double axial_velocity_female =
      std::clamp(-config_.axial_force_velocity_gain * residual.z(),
                 -config_.max_axial_speed, config_.max_axial_speed);

  const Eigen::Matrix4d previous_transform_female_reference_male =
      transform_female_reference_male_;
  const Eigen::Matrix3d previous_rotation =
      transform_female_reference_male_.block<3, 3>(0, 0);
  const Eigen::Vector3d lateral_velocity_female =
      previous_rotation * Eigen::Vector3d(lateral_velocity_body.x(),
                                          lateral_velocity_body.y(), 0.0);
  wrench_lateral_offset_female_ +=
      wrench_integration_dt * lateral_velocity_female.head<2>();
  wrench_lateral_offset_female_ =
      wrench_lateral_offset_female_.cwiseMax(-config_.max_lateral_offset)
          .cwiseMin(config_.max_lateral_offset);
  wrench_axial_offset_female_ =
      std::clamp(wrench_axial_offset_female_ +
                     wrench_integration_dt * axial_velocity_female,
                 -config_.max_axial_offset, config_.max_axial_offset);

  wrench_rotation_offset_ *=
      lie::expRotation(wrench_integration_dt * angular_velocity_body);
  Eigen::Vector3d angular_offset = lie::logRotation(wrench_rotation_offset_);
  angular_offset = angular_offset.cwiseMax(-config_.max_angular_offset)
                       .cwiseMin(config_.max_angular_offset);
  wrench_rotation_offset_ = lie::expRotation(angular_offset);

  const double previous_motion_elapsed = motion_elapsed_;
  motion_elapsed_ = std::clamp(motion_elapsed, 0.0, config_.motion_duration);
  const double blend = quinticBlend(motion_elapsed_ / config_.motion_duration);
  const Eigen::Matrix4d nominal_transform_female_male =
      transformations::interpolateTransform(transform_female_start_male_,
                                            transform_female_goal_male_, blend);
  transform_female_reference_male_ = nominal_transform_female_male;
  if (axial_contact_established_) {
    transform_female_reference_male_(2, 3) = frozen_nominal_axial_female_;
  }
  transform_female_reference_male_.block<2, 1>(0, 3) +=
      wrench_lateral_offset_female_;
  transform_female_reference_male_(2, 3) += wrench_axial_offset_female_;
  transform_female_reference_male_.block<3, 3>(0, 0) =
      nominal_transform_female_male.block<3, 3>(0, 0) * wrench_rotation_offset_;

  WrenchReferenceSample sample;
  sample.transform_base_reference_male =
      transform_base_female_ * transform_female_reference_male_;
  const double reference_dt = std::max(
      wrench_integration_dt, motion_elapsed_ - previous_motion_elapsed);
  if (reference_dt > 0.0) {
    sample.reference_male_body_twist =
        lie::logTransform(previous_transform_female_reference_male.inverse() *
                          transform_female_reference_male_) /
        reference_dt;
  }
  sample.residual_wrench_reference_male = residual;
  sample.motion_finished = capture_elapsed_ >= config_.capture_duration;
  return sample;
}

lie::Vector6d
WrenchReferenceGenerator::processWrench(const lie::Vector6d &wrench) const {
  lie::Vector6d residual =
      wrench.array().sign() *
      (wrench.array().abs() - config_.wrench_deadzone.array()).max(0.0);
  residual =
      residual.cwiseMax(-config_.wrench_limit).cwiseMin(config_.wrench_limit);
  return residual;
}

} // namespace space_assembly_estimation
