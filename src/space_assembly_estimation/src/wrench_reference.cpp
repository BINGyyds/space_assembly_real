#include "space_assembly_estimation/wrench_reference.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace space_assembly_estimation {
namespace {

namespace lie = space_assembly_common::lie_group;

template <typename Derived>
bool finiteNonnegative(const Eigen::MatrixBase<Derived> &value) {
  return value.allFinite() && (value.array() >= 0.0).all();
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
      !std::isfinite(config_.axial_duration) || config_.axial_duration <= 0.0) {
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
  transform_female_reference_male_ =
      transform_base_female_.inverse() * transform_base_reference_male;
  transform_female_goal_male_ = transform_female_goal_male;
  initial_lateral_position_ =
      transform_female_reference_male_.block<2, 1>(0, 3);
  initial_axial_position_ = transform_female_reference_male_(2, 3);
  axial_elapsed_ = 0.0;
  initialized_ = true;
}

WrenchReferenceSample
WrenchReferenceGenerator::update(double dt,
                                 const lie::Vector6d &wrench_reference_male) {
  if (!initialized_) {
    throw std::runtime_error("wrench reference generator is not initialized");
  }
  if (!std::isfinite(dt) || dt < 0.0 || !wrench_reference_male.allFinite()) {
    throw std::runtime_error("wrench reference update input is invalid");
  }

  const lie::Vector6d residual = processWrench(wrench_reference_male);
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

  const Eigen::Vector3d old_position =
      transform_female_reference_male_.block<3, 1>(0, 3);
  const Eigen::Matrix3d old_rotation =
      transform_female_reference_male_.block<3, 3>(0, 0);
  axial_elapsed_ = std::min(config_.axial_duration, axial_elapsed_ + dt);
  const AxialSample axial = axialSample(axial_elapsed_);

  Eigen::Vector3d position_velocity_female =
      old_rotation * Eigen::Vector3d(lateral_velocity_body.x(),
                                     lateral_velocity_body.y(), 0.0);
  position_velocity_female.z() = axial.velocity;
  Eigen::Vector3d new_position = old_position + dt * position_velocity_female;
  new_position.head<2>() =
      new_position.head<2>()
          .cwiseMax(initial_lateral_position_ - config_.max_lateral_offset)
          .cwiseMin(initial_lateral_position_ + config_.max_lateral_offset);
  new_position.z() = axial.position;

  const Eigen::Matrix3d new_rotation =
      old_rotation * lie::expRotation(dt * angular_velocity_body);
  transform_female_reference_male_.block<3, 1>(0, 3) = new_position;
  transform_female_reference_male_.block<3, 3>(0, 0) = new_rotation;

  WrenchReferenceSample sample;
  sample.transform_base_reference_male =
      transform_base_female_ * transform_female_reference_male_;
  sample.reference_male_body_twist.head<3>() =
      new_rotation.transpose() * position_velocity_female;
  sample.reference_male_body_twist.tail<3>() = angular_velocity_body;
  sample.residual_wrench_reference_male = residual;
  sample.axial_acceleration = axial.acceleration;
  sample.axial_finished = axial_elapsed_ >= config_.axial_duration;
  return sample;
}

WrenchReferenceGenerator::AxialSample
WrenchReferenceGenerator::axialSample(double elapsed) const {
  const double duration = config_.axial_duration;
  const double s = std::clamp(elapsed / duration, 0.0, 1.0);
  const double delta =
      transform_female_goal_male_(2, 3) - initial_axial_position_;
  const double h =
      10.0 * std::pow(s, 3) - 15.0 * std::pow(s, 4) + 6.0 * std::pow(s, 5);
  const double h_dot =
      (30.0 * std::pow(s, 2) - 60.0 * std::pow(s, 3) + 30.0 * std::pow(s, 4)) /
      duration;
  const double h_ddot =
      (60.0 * s - 180.0 * std::pow(s, 2) + 120.0 * std::pow(s, 3)) /
      (duration * duration);
  AxialSample sample;
  sample.position = initial_axial_position_ + delta * h;
  if (elapsed < duration) {
    sample.velocity = delta * h_dot;
    sample.acceleration = delta * h_ddot;
  }
  return sample;
}

lie::Vector6d
WrenchReferenceGenerator::processWrench(const lie::Vector6d &wrench) const {
  lie::Vector6d residual =
      wrench.array().sign() *
      (wrench.array().abs() - config_.wrench_deadzone.array()).max(0.0);
  residual =
      residual.cwiseMax(-config_.wrench_limit).cwiseMin(config_.wrench_limit);
  residual.z() = 0.0;
  return residual;
}

} // namespace space_assembly_estimation
