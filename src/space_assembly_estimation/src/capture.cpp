#include "space_assembly_estimation/capture.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <Eigen/LU>
#include <Eigen/SVD>

namespace space_assembly_estimation {
namespace {

namespace transformations = space_assembly_common::transformations;
namespace lie = space_assembly_common::lie_group;

using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Matrix65d = Eigen::Matrix<double, 6, 5>;

Eigen::Matrix3d skew(const Eigen::Vector3d &v) {
  Eigen::Matrix3d w;
  w << 0., -v.z(), v.y(), v.z(), 0., -v.x(), -v.y(), v.x(), 0.;
  return w;
}

template <int N>
Eigen::Matrix<double, N, N> symmetric(const Eigen::Matrix<double, N, N> &matrix) {
  return 0.5 * matrix + 0.5 * matrix.transpose();
}

Eigen::Matrix3d rightJacobian(const Eigen::Vector3d &phi) {
  const double t2 = phi.squaredNorm();
  const Eigen::Matrix3d w = skew(phi);
  double a, b;
  if (t2 < 1e-10) {
    a = .5 - t2 / 24. + t2 * t2 / 720.;
    b = 1. / 6. - t2 / 120. + t2 * t2 / 5040.;
  } else {
    const double t = std::sqrt(t2);
    a = (1. - std::cos(t)) / t2;
    b = (t - std::sin(t)) / (t2 * t);
  }
  return Eigen::Matrix3d::Identity() - a * w + b * (w * w);
}

Eigen::Matrix3d expSo3(const Eigen::Vector3d &phi) {
  const double t2 = phi.squaredNorm();
  const Eigen::Matrix3d w = skew(phi);
  const double t = std::sqrt(t2);
  const double a = t2 < 1e-12 ? 1. - t2 / 6. + t2 * t2 / 120. : std::sin(t) / t;
  const double b = t2 < 1e-12 ? .5 - t2 / 24. + t2 * t2 / 720. : (1. - std::cos(t)) / t2;
  return Eigen::Matrix3d::Identity() + a * w + b * (w * w);
}

Eigen::Vector3d logSo3(const Eigen::Matrix3d &rotation) {
  Eigen::Quaterniond quaternion(rotation);
  quaternion.normalize();
  if (quaternion.w() < 0.) quaternion.coeffs() *= -1.;
  const double norm = quaternion.vec().norm();
  const double factor = norm < 1e-12 ? 2. : 2. * std::atan2(norm, quaternion.w()) / norm;
  return factor * quaternion.vec();
}

struct QpResult {
  Vector5d x;
  bool success;
  int iterations;
};

// Primal active-set solver for min x^T H x / 2 - c^T x subject to G x <= b.
QpResult activeSetQp(const Matrix5d &H, const Vector5d &c, Eigen::MatrixXd G, Eigen::VectorXd b) {
  for (int i = 0; i < G.rows(); ++i) {
    const double norm = G.row(i).norm();
    G.row(i) /= norm;
    b[i] /= norm;
  }
  Vector5d x = Vector5d::Zero();
  std::vector<int> active;
  const Matrix5d inverse_h = H.inverse();
  const auto active_matrix = [&]() {
    Eigen::MatrixXd A(active.size(), 5);
    for (int j = 0; j < static_cast<int>(active.size()); ++j) A.row(j) = G.row(active[j]);
    return A;
  };
  const auto independent = [&](int index) {
    Eigen::MatrixXd A(active.size() + 1, 5);
    for (int j = 0; j < static_cast<int>(active.size()); ++j) A.row(j) = G.row(active[j]);
    A.row(active.size()) = G.row(index);
    const auto singular = Eigen::JacobiSVD<Eigen::MatrixXd>(A).singularValues();
    return (singular.array() > 1e-9).count() > static_cast<int>(active.size());
  };
  for (int i = 0; i < G.rows(); ++i) {
    if (b[i] - G.row(i).dot(x) < 1e-9 && independent(i)) active.push_back(i);
  }
  for (int it = 0; it < 80; ++it) {
    const Vector5d gradient = H * x - c;
    const Vector5d free_step = -inverse_h * gradient;
    Vector5d direction = free_step;
    Eigen::VectorXd multipliers;
    const Eigen::MatrixXd A = active_matrix();
    if (!active.empty()) {
      const Eigen::MatrixXd gram = A * inverse_h * A.transpose();
      multipliers = gram.partialPivLu().solve(A * free_step);
      direction -= inverse_h * A.transpose() * multipliers;
    }
    if (!direction.allFinite() || !multipliers.allFinite()) return {x, false, it + 1};
    if (direction.lpNorm<Eigen::Infinity>() < 2e-9) {
      if (active.empty() || multipliers.minCoeff() >= -2e-8) {
        Vector5d stationarity = gradient;
        if (!active.empty()) stationarity += A.transpose() * multipliers;
        const double residual = std::max(
            {(G * x - b).maxCoeff(), stationarity.lpNorm<Eigen::Infinity>() / std::max(1., c.cwiseAbs().maxCoeff()),
             active.empty() ? 0. : std::max(0., -multipliers.minCoeff())});
        return {x, residual < 2e-7, it + 1};
      }
      Eigen::Index index;
      multipliers.minCoeff(&index);
      active.erase(active.begin() + index);
      continue;
    }
    const Eigen::VectorXd steps = G * direction;
    const Eigen::VectorXd gaps = b - G * x;
    double alpha = 1.;
    int blocker = -1;
    for (int i = 0; i < G.rows(); ++i) {
      if (steps[i] <= 1e-10 || std::find(active.begin(), active.end(), i) != active.end()) continue;
      const double fraction = std::max(0., gaps[i] / steps[i]);
      if (fraction < alpha) {
        alpha = fraction;
        blocker = i;
      }
    }
    x += alpha * direction;
    if (blocker >= 0 && independent(blocker)) active.push_back(blocker);
  }
  return {x, false, 80};
}

double quinticBlend(double normalized_time) {
  const double s = std::clamp(normalized_time, 0.0, 1.0);
  const double s_squared = s * s;
  const double s_cubed = s_squared * s;
  return 10.0 * s_cubed - 15.0 * s_cubed * s + 6.0 * s_cubed * s_squared;
}

} // namespace

Matrix5d racDamping(const Matrix6d &information_target6, const Eigen::Matrix4d &goal, const Vector5d &mobility,
                    double shape_time_s, double time_constant_s) {
  const Eigen::Matrix3d rotation = goal.topLeftCorner<3, 3>();
  Matrix65d B = Matrix65d::Zero();
  B.topLeftCorner<3, 2>() = rotation.transpose().leftCols<2>();
  B.bottomRightCorner<3, 3>().setIdentity();
  Matrix6d adjoint = Matrix6d::Zero();
  adjoint.topLeftCorner<3, 3>() = rotation;
  adjoint.bottomRightCorner<3, 3>() = rotation;
  adjoint.topRightCorner<3, 3>() = skew(goal.topRightCorner<3, 1>()) * rotation;
  const Matrix65d A = -adjoint * B;
  const Matrix5d information_q5 = symmetric<5>(A.transpose() * symmetric<6>(information_target6) * A);
  const Vector5d root_mobility = mobility.array().sqrt();
  const Matrix5d normalized =
      symmetric<5>(root_mobility.asDiagonal() * information_q5 * root_mobility.asDiagonal());
  const double trace = normalized.trace();
  if (!std::isfinite(trace) || trace <= 1e-20) {
    throw std::runtime_error("registration information gives no RAC damping shape");
  }
  const Matrix5d shape = 0.2 * Matrix5d::Identity() + 0.8 * (normalized / (trace / 5.));
  const Vector5d inverse_root = root_mobility.cwiseInverse();
  const Matrix5d stiffness =
      symmetric<5>(inverse_root.asDiagonal() * shape * inverse_root.asDiagonal() / time_constant_s);
  Matrix5d damping = mobility.cwiseInverse().asDiagonal();
  damping += shape_time_s * stiffness;
  return damping;
}

RacStep::RacStep(const Matrix5d &damping, const Vector5d &max_body_speed, const Vector5d &correction_box)
    : damping_(damping), max_body_speed_(max_body_speed), correction_box_(correction_box) {}

RacStepResult RacStep::step(const Eigen::Matrix3d &R, const Vector5d &q, const Vector6d &w, double dt) const {
  const Eigen::Matrix2d lateral = R.topLeftCorner<2, 2>();
  if (Eigen::JacobiSVD<Eigen::Matrix2d>(lateral).singularValues().minCoeff() <= 1e-12) {
    throw std::runtime_error("RAC: singular lateral projection");
  }
  const Eigen::Matrix2d inverse_lateral = lateral.inverse();
  const Eigen::Matrix3d jacobian = rightJacobian(q.tail<3>());
  // Generalized effort F_c = B^T F and the map M from coordinate rate to body rate.
  Vector5d effort;
  effort.head<2>() = R.topRows<2>() * w.head<3>();
  effort.tail<3>() = jacobian.transpose() * w.tail<3>();
  Matrix5d M = Matrix5d::Zero();
  M.topLeftCorner<2, 2>() = inverse_lateral;
  M.bottomRightCorner<3, 3>() = jacobian;

  RacStepResult result;
  result.generalized_effort = effort;
  const auto finish = [&](const Vector5d &velocity, double fraction) {
    const Vector5d displacement = dt * velocity;
    result.q_new = q + displacement;
    result.coordinate_velocity = velocity;
    result.dissipation_j = dt > 0. ? displacement.dot(damping_ * displacement) / dt : 0.;
    result.work_j = effort.dot(displacement);
    result.step_fraction = fraction;
    if (!result.q_new.allFinite()) throw std::runtime_error("RAC: nonfinite correction");
    return result;
  };
  if (dt == 0. || effort.isZero(0.)) return finish(Vector5d::Zero(), 1.);

  Vector5d velocity = damping_.partialPivLu().solve(effort);
  // Keep zero velocity feasible when roundoff leaves q just outside a face;
  // further outward motion is forbidden.
  const Vector5d lower = (-correction_box_ - q).cwiseMin(0.0) / dt;
  const Vector5d upper = (correction_box_ - q).cwiseMax(0.0) / dt;
  const auto feasible = [&](const Vector5d &v) {
    return v.allFinite() && (v - lower).minCoeff() >= -1e-10 && (v - upper).maxCoeff() <= 1e-10 &&
           ((M * v).cwiseAbs() - max_body_speed_).maxCoeff() <= 1e-10;
  };
  if (feasible(velocity)) {
    result.status = "free";
  } else {
    // Solve in speed-normalized coordinates.
    const Vector5d &s = max_body_speed_;
    Matrix5d H = s.asDiagonal() * damping_ * s.asDiagonal();
    std::vector<double> diagonal(5);
    for (int i = 0; i < 5; ++i) diagonal[i] = H(i, i);
    std::sort(diagonal.begin(), diagonal.end());
    const double norm = diagonal[2];
    H /= norm;
    const Vector5d c = effort.cwiseProduct(s) / norm;
    const Matrix5d C = s.cwiseInverse().asDiagonal() * M * s.asDiagonal();
    Eigen::MatrixXd G(20, 5);
    G << C, -C, Matrix5d::Identity(), -Matrix5d::Identity();
    Eigen::VectorXd b(20);
    b << Eigen::VectorXd::Ones(10), upper.cwiseQuotient(s), -lower.cwiseQuotient(s);
    const QpResult qp = activeSetQp(H, c, G, b);
    result.status = "constrained";
    result.qp_iterations = qp.iterations;
    if (!qp.success) {
      result.success = false;
      return finish(Vector5d::Zero(), 0.);
    }
    velocity = qp.x.cwiseProduct(s);
  }
  if (!feasible(velocity)) {
    result.status = "infeasible_hold";
    result.success = false;
    return finish(Vector5d::Zero(), 0.);
  }
  // Shrink the whole step until the finite rotation respects the rate bound.
  double alpha = 1.;
  const Eigen::Matrix3d current = expSo3(q.tail<3>());
  for (int i = 0; i < 24; ++i) {
    const Vector5d updated = q + dt * alpha * velocity;
    Vector5d body;
    body.head<2>() = inverse_lateral * (alpha * velocity.head<2>());
    body.tail<3>() = logSo3(current.transpose() * expSo3(updated.tail<3>())) / dt;
    const double ratio = body.cwiseAbs().cwiseQuotient(max_body_speed_).maxCoeff();
    if (ratio <= 1. + 1e-11) {
      const RacStepResult candidate = finish(alpha * velocity, alpha);
      // The applied step must not do less work than it dissipates (Lemma 1).
      if (candidate.work_j - candidate.dissipation_j < -1e-12) {
        result.status = "work_check_hold";
        result.success = false;
        return finish(Vector5d::Zero(), 0.);
      }
      return candidate;
    }
    alpha *= std::min(.999999999, (1. - 1e-10) / ratio);
  }
  result.status = "finite_rate_hold";
  result.success = false;
  return finish(Vector5d::Zero(), 0.);
}

CaptureReference::CaptureReference(CaptureConfig config) : config_(std::move(config)) {}

void CaptureReference::enableRac(const Matrix5d &damping) {
  Vector5d max_body_speed;
  max_body_speed << config_.max_lateral_speed, config_.max_angular_speed;
  Vector5d correction_box;
  correction_box << config_.max_lateral_offset, config_.max_angular_offset;
  rac_ = std::make_unique<RacStep>(damping, max_body_speed, correction_box);
}

void CaptureReference::reset(const Eigen::Matrix4d &transform_base_female,
                             const Eigen::Matrix4d &transform_base_reference_male,
                             const Eigen::Matrix4d &transform_female_goal_male) {
  transform_base_female_ = transform_base_female;
  transform_female_start_male_ = transform_base_female_.inverse() * transform_base_reference_male;
  transform_female_reference_male_ = transform_female_start_male_;
  transform_female_goal_male_ = transform_female_goal_male;
  lateral_offset_female_.setZero();
  rotation_offset_.setIdentity();
  axial_offset_female_ = 0.0;
  frozen_nominal_axial_female_ = 0.0;
  axial_force_at_contact_ = 0.0;
  motion_elapsed_ = 0.0;
  capture_elapsed_ = 0.0;
  axial_contact_established_ = false;
  initialized_ = true;
}

CaptureSample CaptureReference::update(double wrench_integration_dt, double motion_elapsed,
                                       const Vector6d &wrench_reference_male, bool wrench_valid,
                                       bool axial_contact_established, double axial_contact_elapsed) {
  if (!initialized_) throw std::runtime_error("capture reference is not initialized");

  if (capture_elapsed_ >= config_.capture_duration) {
    CaptureSample held;
    held.transform_base_reference_male = transform_base_female_ * transform_female_reference_male_;
    held.motion_finished = true;
    return held;
  }
  // One clock for every system. Contact time only drives the axial force ramp
  // and never extends the budget; a late tick is clipped at the deadline.
  const double next_capture_elapsed = std::clamp(motion_elapsed, capture_elapsed_, config_.capture_duration);
  wrench_integration_dt = std::min(wrench_integration_dt, next_capture_elapsed - capture_elapsed_);
  capture_elapsed_ = next_capture_elapsed;

  if (axial_contact_established && !axial_contact_established_) {
    if (!wrench_valid) throw std::runtime_error("axial contact cannot be established without a valid wrench");
    axial_contact_established_ = true;
    frozen_nominal_axial_female_ = transform_female_reference_male_(2, 3);
    axial_force_at_contact_ = wrench_reference_male.z();
    axial_offset_female_ = 0.0;
  }

  // Axial loop: ramp from the force at contact to the target force.
  Vector6d residual = Vector6d::Zero();
  if (wrench_valid && axial_contact_established_) {
    const double blend = quinticBlend(axial_contact_elapsed / config_.axial_force_activation_duration);
    const double target = axial_force_at_contact_ + blend * (config_.target_axial_force - axial_force_at_contact_);
    const double error = target - wrench_reference_male.z();
    const double deadzoned = std::copysign(std::max(0.0, std::abs(error) - config_.axial_force_deadzone), error);
    residual.z() = std::clamp(deadzoned, -config_.axial_force_limit, config_.axial_force_limit);
  }
  const double axial_velocity = std::clamp(-config_.axial_force_velocity_gain * residual.z(),
                                           -config_.max_axial_speed, config_.max_axial_speed);

  const Eigen::Matrix4d previous_transform_female_reference_male = transform_female_reference_male_;
  Vector6d signed_wrench = wrench_reference_male;
  signed_wrench.head<3>() *= config_.force_sign;
  signed_wrench.tail<3>() *= config_.moment_sign;
  RacStepResult rac_result;
  if (rac_) {
    if (!wrench_valid && wrench_integration_dt > 0.0) {
      throw std::runtime_error("RAC update requires a fresh wrench");
    }
    Vector5d q;
    q << lateral_offset_female_, logSo3(rotation_offset_);
    rac_result = rac_->step(previous_transform_female_reference_male.block<3, 3>(0, 0), q, signed_wrench,
                            wrench_integration_dt);
    if (!rac_result.success) throw std::runtime_error("RAC update failed: " + rac_result.status);
    lateral_offset_female_ = rac_result.q_new.head<2>();
    rotation_offset_ = expSo3(rac_result.q_new.tail<3>());
  }
  axial_offset_female_ = std::clamp(axial_offset_female_ + wrench_integration_dt * axial_velocity,
                                    -config_.max_axial_offset, config_.max_axial_offset);

  const double previous_motion_elapsed = motion_elapsed_;
  motion_elapsed_ = std::clamp(capture_elapsed_, 0.0, config_.motion_duration);
  const Eigen::Matrix4d nominal = transformations::interpolateTransform(
      transform_female_start_male_, transform_female_goal_male_, quinticBlend(motion_elapsed_ / config_.motion_duration));
  transform_female_reference_male_ = nominal;
  if (axial_contact_established_) transform_female_reference_male_(2, 3) = frozen_nominal_axial_female_;
  transform_female_reference_male_.block<2, 1>(0, 3) += lateral_offset_female_;
  transform_female_reference_male_(2, 3) += axial_offset_female_;
  transform_female_reference_male_.block<3, 3>(0, 0) = nominal.block<3, 3>(0, 0) * rotation_offset_;

  CaptureSample sample;
  sample.transform_base_reference_male = transform_base_female_ * transform_female_reference_male_;
  const double reference_dt = std::max(wrench_integration_dt, motion_elapsed_ - previous_motion_elapsed);
  if (reference_dt > 0.0) {
    sample.reference_male_body_twist =
        lie::logTransform(previous_transform_female_reference_male.inverse() * transform_female_reference_male_) /
        reference_dt;
  }
  sample.residual_wrench_reference_male = rac_ ? signed_wrench : residual;
  sample.has_rac_step = static_cast<bool>(rac_);
  sample.rac_dt = wrench_integration_dt;
  sample.rac = rac_result;
  sample.motion_finished = capture_elapsed_ >= config_.capture_duration;
  return sample;
}

} // namespace space_assembly_estimation
