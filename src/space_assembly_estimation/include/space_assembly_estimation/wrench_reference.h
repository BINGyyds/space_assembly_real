#pragma once

#include <Eigen/Core>
#include <memory>
#include <string>
#include <space_assembly_estimation/research_anchored_step.h>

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
  // Axial force is expressed in the male frame. The task converts the
  // user-facing attachment-frame target before constructing the generator.
  double target_axial_force = 0.0;
  double axial_force_activation_duration = 1.0;
  double axial_force_hold_duration = 5.0;
  double axial_force_velocity_gain = 0.0003;
  double axial_force_deadzone = 0.15;
  double axial_force_limit = 5.0;
  double max_axial_speed = 0.0005;
  double max_axial_offset = 0.002;
  double motion_duration = 5.0;
  double approach_timeout = 10.0;
  // Starts at confirmed contact; nominal interpolation keeps its original clock.
  double capture_duration = 10.0;
  double anchor_relaxation_time_s = 1.0;
};

struct WrenchReferenceSample {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d transform_base_reference_male = Eigen::Matrix4d::Identity();
  space_assembly_common::lie_group::Vector6d reference_male_body_twist =
      space_assembly_common::lie_group::Vector6d::Zero();
  space_assembly_common::lie_group::Vector6d residual_wrench_reference_male =
      space_assembly_common::lie_group::Vector6d::Zero();
  bool motion_finished = false;
  // Research diagnostics are explicit; legacy WGRA remains the default.
  std::string correction_backend = "wgra";
  std::string registration_anchor_id;
  bool has_anchor_diagnostics = false;
  double anchor_step_dt = 0.0;
  capture_research::Result anchor_diagnostics;
};

class WrenchReferenceGenerator {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit WrenchReferenceGenerator(WrenchReferenceConfig config);

  // Call once before reset, after a validated live registration response.
  // This seam does NOT compute, load, or fabricate registration information.
  void enableResearchRegistrationAnchor(
      const capture_research::M5 &stiffness, const std::string &anchor_id);

  void reset(const Eigen::Matrix4d &transform_base_female,
             const Eigen::Matrix4d &transform_base_reference_male,
             const Eigen::Matrix4d &transform_female_goal_male);

  WrenchReferenceSample update(
      double wrench_integration_dt, double motion_elapsed,
      const space_assembly_common::lie_group::Vector6d &wrench_reference_male,
      bool wrench_valid = true, bool axial_contact_established = false,
      double axial_contact_elapsed = 0.0);

  bool initialized() const noexcept { return initialized_; }

private:
  space_assembly_common::lie_group::Vector6d
  processWrench(const space_assembly_common::lie_group::Vector6d &wrench) const;

  WrenchReferenceConfig config_;
  std::unique_ptr<capture_research::AnchoredStep> research_anchor_;
  std::string research_anchor_id_;
  Eigen::Matrix4d transform_base_female_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_female_start_male_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_female_reference_male_ =
      Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_female_goal_male_ = Eigen::Matrix4d::Identity();
  Eigen::Vector2d wrench_lateral_offset_female_ = Eigen::Vector2d::Zero();
  double wrench_axial_offset_female_ = 0.0;
  double frozen_nominal_axial_female_ = 0.0;
  double axial_force_at_contact_ = 0.0;
  Eigen::Matrix3d wrench_rotation_offset_ = Eigen::Matrix3d::Identity();
  double motion_elapsed_ = 0.0;
  double capture_elapsed_ = 0.0;
  bool axial_contact_established_ = false;
  bool initialized_ = false;
};

} // namespace space_assembly_estimation
