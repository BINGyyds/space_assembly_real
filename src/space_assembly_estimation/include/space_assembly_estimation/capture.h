#pragma once

// Capture stage shared by every docking system: the final-contact gate, the
// nominal descent with its axial force loop, and the RAC correction of the
// lateral position and orientation.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>

#include <Eigen/Core>

#include <space_assembly_common/geometry.h>

namespace space_assembly_estimation {

using Vector5d = Eigen::Matrix<double, 5, 1>;
using Matrix5d = Eigen::Matrix<double, 5, 5>;
using Vector6d = space_assembly_common::lie_group::Vector6d;

// Height and the descent axis belong to the visual-prior frame; only lateral
// position and orientation come from the adopted (possibly corrected) target.
inline Eigen::Matrix4d preCapturePose(const Eigen::Matrix4d &prior, const Eigen::Matrix4d &adopted,
                                      double height) {
  Eigen::Matrix4d local = prior.inverse() * adopted;
  local(2, 3) = height;
  return prior * local;
}

// All methods return to exactly the same visual-prior pose before the clock starts.
inline Eigen::Matrix4d commonPreCapturePose(const Eigen::Matrix4d &prior, double height) {
  return preCapturePose(prior, prior, height);
}

// Contact selects the adjustment start, never its global deadline.
inline double remainingCaptureBudget(double elapsed, double execute_duration) {
  return std::max(0.0, execute_duration - elapsed);
}

// Confirms the final-descent contact from fresh, new force samples above the
// threshold for the debounce time. Once confirmed, contact loss is ignored.
class FinalContactGate {
public:
  void begin(double stamp, double force_threshold, double debounce) {
    start_ = stamp;
    threshold_ = force_threshold;
    debounce_ = debounce;
    candidate_ = last_stamp_ = -1.0;
    last_sequence_ = 0;
    seen_ = confirmed_ = false;
  }

  bool observe(double now, double force_stamp, double pose_stamp, std::uint64_t sequence,
               double directed_force) {
    if (confirmed_) return true;
    if (!std::isfinite(directed_force) || force_stamp <= start_ || pose_stamp <= start_ ||
        now - force_stamp > 0.1 || now - pose_stamp > 0.1 || force_stamp - now > 0.001 ||
        pose_stamp - now > 0.001) {
      candidate_ = -1.0;
      return false;
    }
    if (seen_ && (sequence <= last_sequence_ || force_stamp <= last_stamp_)) return false;
    if (seen_ && force_stamp - last_stamp_ > 0.1) candidate_ = -1.0;
    seen_ = true;
    last_sequence_ = sequence;
    last_stamp_ = force_stamp;
    if (directed_force < threshold_) {
      candidate_ = -1.0;
      return false;
    }
    if (candidate_ < 0.0) candidate_ = force_stamp;
    confirmed_ = force_stamp - candidate_ >= debounce_;
    return confirmed_;
  }

private:
  double start_{0.0}, threshold_{0.8}, debounce_{0.05};
  double candidate_{-1.0}, last_stamp_{-1.0};
  std::uint64_t last_sequence_{0};
  bool seen_{false}, confirmed_{false};
};

// RAC damping D = diag(1/G) + shape_time * K from the registration information
// at the adopted target. information_target6 is the Gauss-Newton curvature for
// a target-local right perturbation [x y z rx ry rz] (m, rad); goal is the
// nominal terminal male pose in the target frame; mobility G holds the force
// and moment velocity gains. K shapes the damping only and is not a spring:
//   Iq = A^T I6 A, A = -Ad(goal) B,  B = diag(R_goal^T E_xy, I3)
//   S  = sqrt(G) Iq sqrt(G),  shape = 0.2 I + 0.8 S / (tr(S) / 5)
//   K  = G^-1/2 shape G^-1/2 / time_constant
Matrix5d racDamping(const Eigen::Matrix<double, 6, 6> &information_target6, const Eigen::Matrix4d &goal,
                    const Vector5d &mobility, double shape_time_s, double time_constant_s = 5.0);

struct RacStepResult {
  Vector5d q_new = Vector5d::Zero();
  Vector5d coordinate_velocity = Vector5d::Zero();
  Vector5d generalized_effort = Vector5d::Zero();
  std::string status = "hold";
  bool success = true;
  int qp_iterations = 0;
  double step_fraction = 1.0;
  double work_j = 0.0;         // F_c^T dq
  double dissipation_j = 0.0;  // dq^T D dq / dt; never exceeds work_j
};

// One RAC update: minimise dq^T D dq / (2 dt) - F_c^T dq over the cumulative
// correction box and the linearised body-rate bounds, then shrink the whole
// step if the finite rotation would exceed the rate bound.
// q = [lateral xy in the target frame (m), right rotation vector (rad)].
class RacStep {
public:
  RacStep(const Matrix5d &damping, const Vector5d &max_body_speed, const Vector5d &correction_box);
  // R: target -> current reference rotation; w: signed wrench at the reference.
  RacStepResult step(const Eigen::Matrix3d &R, const Vector5d &q, const Vector6d &w, double dt) const;
  const Matrix5d &damping() const { return damping_; }

private:
  Matrix5d damping_;
  Vector5d max_body_speed_;
  Vector5d correction_box_;
};

struct CaptureConfig {
  // RAC: velocity gains G (force, moment), signs and limits.
  Eigen::Vector2d force_velocity_gain = Eigen::Vector2d::Constant(0.03);
  Eigen::Vector3d moment_velocity_gain = Eigen::Vector3d::Constant(3.0);
  double force_sign = 1.0;
  double moment_sign = 1.0;
  Eigen::Vector2d max_lateral_speed = Eigen::Vector2d::Constant(0.001);
  Eigen::Vector3d max_angular_speed = Eigen::Vector3d::Constant(0.008726646259971648);
  Eigen::Vector2d max_lateral_offset = Eigen::Vector2d::Constant(0.01);
  Eigen::Vector3d max_angular_offset = Eigen::Vector3d::Constant(0.03490658503988659);
  double capture_shape_time_s = 1.0;
  // Axial force loop, male frame (the task converts the attachment-frame target).
  double target_axial_force = 0.0;
  double axial_force_activation_duration = 1.0;
  double axial_force_hold_duration = 5.0;
  double axial_force_velocity_gain = 0.0003;
  double axial_force_deadzone = 0.15;
  double axial_force_limit = 5.0;
  double max_axial_speed = 0.0005;
  double max_axial_offset = 0.002;
  // Nominal motion time and the whole capture budget, both from capture entry.
  double motion_duration = 5.0;
  double capture_duration = 10.0;

  Vector5d mobility() const {
    Vector5d value;
    value << force_velocity_gain, moment_velocity_gain;
    return value;
  }
};

struct CaptureSample {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d transform_base_reference_male = Eigen::Matrix4d::Identity();
  Vector6d reference_male_body_twist = Vector6d::Zero();
  // Axial force error for the axial-only capture; the signed wrench for RAC.
  Vector6d residual_wrench_reference_male = Vector6d::Zero();
  bool motion_finished = false;
  bool has_rac_step = false;
  double rac_dt = 0.0;
  RacStepResult rac;
};

// Capture reference shared by all systems. Every system runs the nominal
// quintic descent and the axial force loop; the lateral and rotational RAC
// correction runs only after enableRac().
class CaptureReference {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit CaptureReference(CaptureConfig config);

  // Call once before reset() with the damping from racDamping().
  void enableRac(const Matrix5d &damping);
  bool racEnabled() const { return static_cast<bool>(rac_); }

  void reset(const Eigen::Matrix4d &transform_base_female, const Eigen::Matrix4d &transform_base_reference_male,
             const Eigen::Matrix4d &transform_female_goal_male);

  CaptureSample update(double wrench_integration_dt, double motion_elapsed, const Vector6d &wrench_reference_male,
                       bool wrench_valid = true, bool axial_contact_established = false,
                       double axial_contact_elapsed = 0.0);

private:
  CaptureConfig config_;
  std::unique_ptr<RacStep> rac_;
  Eigen::Matrix4d transform_base_female_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_female_start_male_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_female_reference_male_ = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d transform_female_goal_male_ = Eigen::Matrix4d::Identity();
  Eigen::Vector2d lateral_offset_female_ = Eigen::Vector2d::Zero();
  Eigen::Matrix3d rotation_offset_ = Eigen::Matrix3d::Identity();
  double axial_offset_female_ = 0.0;
  double frozen_nominal_axial_female_ = 0.0;
  double axial_force_at_contact_ = 0.0;
  double motion_elapsed_ = 0.0;
  double capture_elapsed_ = 0.0;
  bool axial_contact_established_ = false;
  bool initialized_ = false;
};

} // namespace space_assembly_estimation
