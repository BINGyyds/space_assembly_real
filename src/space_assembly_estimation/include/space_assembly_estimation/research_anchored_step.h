#pragma once

// Research-only numerical kernel. No robot/ROS/clock/registration side effects.
#include <Eigen/Core>
#include <string>

namespace capture_research {
using V5 = Eigen::Matrix<double, 5, 1>;
using V6 = Eigen::Matrix<double, 6, 1>;
using M5 = Eigen::Matrix<double, 5, 5>;

struct Config {
  V5 mobility;
  M5 stiffness;
  V5 max_body_speed;
  V5 correction_box;
  // Internal anchor relaxation; distinct from the 5 s stiffness design scale.
  double relaxation_time_s = 1.0;
};

struct Result {
  V5 q_new = V5::Zero();
  V5 anchor_before = V5::Zero();
  V5 anchor_after = V5::Zero();
  V5 body_override = V5::Zero();
  V5 coordinate_velocity = V5::Zero();
  V5 generalized_effort = V5::Zero();
  std::string status = "hold";
  bool solver_success = true;
  int iterations = 0;
  double kkt = 0.;
  double storage_before_j = 0.;
  double storage_after_j = 0.;
  double sampled_generalized_work_j = 0.;
  double dissipation_j = 0.;
  double reference_dissipation_j = 0.;
  double anchor_dissipation_j = 0.;
  double quadratic_remainder_j = 0.;
  double certificate_margin_j = 0.;
  double finite_step_fraction = 1.;
  double box_violation = 0.;
  double body_speed_violation = 0.;
};

class AnchoredStep {
 public:
  explicit AnchoredStep(Config config);
  // A new capture starts from q = a = 0; never retain a previous run's center.
  void reset() noexcept { anchor_center_.setZero(); }
  const V5& anchorCenter() const noexcept { return anchor_center_; }
  // R: estimated target/female -> current reference-male rotation.
  // q: target xy correction [m], followed by Log(R_c) [rad].
  // w: full signed [force, moment] at reference-male origin, in that frame.
  // dt: remaining active correction time; 0 freezes q AND the internal center.
  // Caller owns the 10+2 s gate. Only a validated successful step commits a.
  Result step(const Eigen::Matrix3d& R, const V5& q, const V6& w,
              double dt);
 private:
  Config c_;
  V5 anchor_center_ = V5::Zero();
};

Eigen::Matrix3d exp_so3(const Eigen::Vector3d& phi);
Eigen::Vector3d log_so3(const Eigen::Matrix3d& rotation);
Eigen::Matrix3d right_jacobian(const Eigen::Vector3d& phi);
}  // namespace capture_research
