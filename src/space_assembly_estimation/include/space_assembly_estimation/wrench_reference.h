#pragma once

#include <Eigen/Core>

#include <space_assembly_common/geometry.h>

namespace space_assembly_estimation {

struct WrenchReferenceConfig {
  Eigen::Vector2d force_velocity_gain = Eigen::Vector2d::Constant(0.04);
  Eigen::Vector3d moment_velocity_gain = Eigen::Vector3d::Constant(5.0);
  double force_sign = 1.0;
  double moment_sign = 1.0;
  space_assembly_common::lie_group::Vector6d wrench_deadzone =
      space_assembly_common::lie_group::Vector6d::Zero();
  space_assembly_common::lie_group::Vector6d wrench_limit =
      (space_assembly_common::lie_group::Vector6d() << 5.0, 5.0, 0.0, 1.0, 1.0,
       1.0)
          .finished();
  Eigen::Vector2d max_lateral_speed = Eigen::Vector2d::Constant(0.001);
  Eigen::Vector3d max_angular_speed =
      Eigen::Vector3d::Constant(0.008726646259971648);
  Eigen::Vector2d max_lateral_offset = Eigen::Vector2d::Constant(0.01);
  Eigen::Vector3d max_angular_offset =
      Eigen::Vector3d::Constant(0.03490658503988659);
  double motion_duration = 5.0;
};

struct WrenchReferenceSample {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d transform_base_reference_male = Eigen::Matrix4d::Identity();
  space_assembly_common::lie_group::Vector6d reference_male_body_twist =
      space_assembly_common::lie_group::Vector6d::Zero();
  space_assembly_common::lie_group::Vector6d residual_wrench_reference_male =
      space_assembly_common::lie_group::Vector6d::Zero();
  bool motion_finished = false;
};

class WrenchReferenceGenerator {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit WrenchReferenceGenerator(WrenchReferenceConfig config);

  void reset(const Eigen::Matrix4d &transform_base_female,
             const Eigen::Matrix4d &transform_base_reference_male,
             const Eigen::Matrix4d &transform_female_goal_male);

  WrenchReferenceSample update(
      double wrench_integration_dt, double motion_elapsed,
      const space_assembly_common::lie_group::Vector6d &wrench_reference_male);

  bool initialized() const noexcept { return initialized_; }

private:
  space_assembly_common::lie_group::Vector6d
  processWrench(const space_assembly_common::lie_group::Vector6d &wrench) const;

  WrenchReferenceConfig config_;
  Eigen::Matrix4d transform_base_female_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_female_start_male_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_female_reference_male_ =
      Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_female_goal_male_ = Eigen::Matrix4d::Identity();
  Eigen::Vector2d wrench_lateral_offset_female_ = Eigen::Vector2d::Zero();
  Eigen::Matrix3d wrench_rotation_offset_ = Eigen::Matrix3d::Identity();
  double motion_elapsed_ = 0.0;
  bool initialized_ = false;
};

} // namespace space_assembly_estimation
