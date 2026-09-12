#include "space_assembly_estimation/research_anchored_step.h"
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <Eigen/LU>
#include <Eigen/SVD>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>
#include <vector>

namespace capture_research {
namespace {
Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
  Eigen::Matrix3d W;
  W << 0., -v.z(), v.y(), v.z(), 0., -v.x(), -v.y(), v.x(), 0.;
  return W;
}
struct QpResult {
  V5 x;
  bool success;
  int iterations;
  double residual;
};

// Same absolute rank threshold and primal active-set convention as controller.py.
QpResult active_qp(const M5& H, const V5& c, Eigen::MatrixXd G,
                   Eigen::VectorXd b) {
  for (int i = 0; i < G.rows(); ++i) {
    const double norm = G.row(i).norm();
    if (!(norm > 0.) || !std::isfinite(norm))
      throw std::runtime_error("invalid constraint row");
    G.row(i) /= norm;
    b[i] /= norm;
  }
  V5 x = V5::Zero();
  std::vector<int> active;
  const M5 invH = H.inverse();
  if (!invH.allFinite()) throw std::runtime_error("invalid QP inverse");
  auto active_matrix = [&]() {
    Eigen::MatrixXd A(active.size(), 5);
    for (int j = 0; j < static_cast<int>(active.size()); ++j)
      A.row(j) = G.row(active[j]);
    return A;
  };
  auto independent = [&](int index) {
    Eigen::MatrixXd A(active.size() + 1, 5);
    for (int j = 0; j < static_cast<int>(active.size()); ++j)
      A.row(j) = G.row(active[j]);
    A.row(active.size()) = G.row(index);
    const auto singular = Eigen::JacobiSVD<Eigen::MatrixXd>(A).singularValues();
    return (singular.array() > 1e-9).count() > static_cast<int>(active.size());
  };
  for (int i = 0; i < G.rows(); ++i)
    if (b[i] - G.row(i).dot(x) < 1e-9 && independent(i)) active.push_back(i);
  for (int it = 0; it < 80; ++it) {
    const V5 gradient = H * x - c;
    const V5 free_step = -invH * gradient;
    V5 direction = free_step;
    Eigen::VectorXd lm;
    Eigen::MatrixXd A = active_matrix();
    if (!active.empty()) {
      const Eigen::MatrixXd gram = A * invH * A.transpose();
      lm = gram.partialPivLu().solve(A * free_step);
      direction -= invH * A.transpose() * lm;
    }
    if (!direction.allFinite() || !lm.allFinite())
      return {x, false, it + 1, std::numeric_limits<double>::infinity()};
    if (direction.lpNorm<Eigen::Infinity>() < 2e-9) {
      if (active.empty() || lm.minCoeff() >= -2e-8) {
        V5 stationarity = gradient;
        if (!active.empty()) stationarity += A.transpose() * lm;
        const double residual = std::max({(G*x-b).maxCoeff(),
            stationarity.lpNorm<Eigen::Infinity>() / std::max(1., c.cwiseAbs().maxCoeff()),
            active.empty() ? 0. : std::max(0., -lm.minCoeff())});
        return {x, residual < 2e-7, it + 1, residual};
      }
      Eigen::Index index;
      lm.minCoeff(&index);
      active.erase(active.begin() + index);
      continue;
    }
    const Eigen::VectorXd gs = G * direction;
    const Eigen::VectorXd gaps = b - G * x;
    double alpha = 1.;
    int blocker = -1;
    for (int i = 0; i < G.rows(); ++i) {
      if (gs[i] <= 1e-10 || std::find(active.begin(), active.end(), i) != active.end()) continue;
      const double fraction = std::max(0., gaps[i] / gs[i]);
      if (fraction < alpha) { alpha = fraction; blocker = i; }
    }
    x += alpha * direction;
    if (blocker >= 0 && independent(blocker)) active.push_back(blocker);
  }
  return {x, false, 80, std::numeric_limits<double>::infinity()};
}
}  // namespace

Eigen::Matrix3d right_jacobian(const Eigen::Vector3d& phi) {
  const double t2 = phi.squaredNorm();
  const Eigen::Matrix3d W = skew(phi);
  double a, b;
  if (t2 < 1e-10) {
    a = .5 - t2/24. + t2*t2/720.;
    b = 1./6. - t2/120. + t2*t2/5040.;
  } else {
    const double t = std::sqrt(t2);
    a = (1.-std::cos(t))/t2;
    b = (t-std::sin(t))/(t2*t);
  }
  return Eigen::Matrix3d::Identity() - a*W + b*(W*W);
}

Eigen::Matrix3d exp_so3(const Eigen::Vector3d& phi) {
  const double t2 = phi.squaredNorm();
  const Eigen::Matrix3d W = skew(phi);
  const double t = std::sqrt(t2);
  const double a = t2 < 1e-12 ? 1.-t2/6.+t2*t2/120. : std::sin(t)/t;
  const double b = t2 < 1e-12 ? .5-t2/24.+t2*t2/720. : (1.-std::cos(t))/t2;
  return Eigen::Matrix3d::Identity() + a*W + b*(W*W);
}

Eigen::Vector3d log_so3(const Eigen::Matrix3d& R) {
  Eigen::Quaterniond quaternion(R);
  quaternion.normalize();
  if (quaternion.w() < 0.) quaternion.coeffs() *= -1.;
  const double norm = quaternion.vec().norm();
  const double factor = norm < 1e-12 ? 2. : 2.*std::atan2(norm, quaternion.w())/norm;
  return factor * quaternion.vec();
}

AnchoredStep::AnchoredStep(Config config) : c_(std::move(config)) {
  if (!c_.mobility.allFinite() || !c_.stiffness.allFinite() ||
      !c_.max_body_speed.allFinite() || !c_.correction_box.allFinite())
    throw std::invalid_argument("finite configuration required");
  if (c_.mobility.minCoeff() <= 0. || c_.max_body_speed.minCoeff() <= 0. ||
      c_.correction_box.minCoeff() <= 0. ||
      !std::isfinite(c_.relaxation_time_s) || c_.relaxation_time_s <= 0.)
    throw std::invalid_argument("positive configuration required");
  if ((c_.stiffness-c_.stiffness.transpose()).cwiseAbs().maxCoeff() > 1e-12)
    throw std::invalid_argument("symmetric stiffness required");
  Eigen::SelfAdjointEigenSolver<M5> eig(c_.stiffness);
  if (eig.info() != Eigen::Success || eig.eigenvalues().minCoeff() < -1e-12)
    throw std::invalid_argument("PSD stiffness required");
  if (c_.correction_box.tail<3>().norm() >= std::acos(-1.))
    throw std::invalid_argument("Log box must lie inside pi ball");
}

Result AnchoredStep::step(const Eigen::Matrix3d& R, const V5& q,
                          const V6& w, double dt) {
  if (!R.allFinite() || !q.allFinite() || !w.allFinite() || !std::isfinite(dt) || dt < 0.)
    throw std::invalid_argument("finite state/nonnegative step required");
  if ((q.cwiseAbs()-c_.correction_box).maxCoeff() > 1e-11)
    throw std::invalid_argument("infeasible initial correction");
  if ((R.transpose()*R-Eigen::Matrix3d::Identity()).norm() > 1e-7 || R.determinant() < .999999)
    throw std::invalid_argument("invalid rotation");
  const Eigen::Matrix2d A = R.topLeftCorner<2,2>();
  Eigen::JacobiSVD<Eigen::Matrix2d> projection(A);
  // Explicit guard for an undefined lateral inverse; normal ±2° task inputs pass.
  if (projection.singularValues().minCoeff() <= 1e-12)
    throw std::invalid_argument("singular lateral projection");
  const Eigen::Matrix2d invA = A.inverse();
  const Eigen::Matrix3d Jr = right_jacobian(q.tail<3>());
  V5 Q;
  Q.head<2>() = R.topRows<2>() * w.head<3>();
  Q.tail<3>() = Jr.transpose() * w.tail<3>();
  M5 M = M5::Zero();
  M.topLeftCorner<2,2>() = invA;
  M.bottomRightCorner<3,3>() = Jr;
  if (!Q.allFinite() || !M.allFinite()) throw std::runtime_error("nonfinite effort or coordinate map");
  Result result;
  result.generalized_effort = Q;
  const V5 anchor_before = anchor_center_;
  // Analytically eliminate the internal center from the joint convex update.
  // 1/(1+T/dt) avoids overflow in T+dt for finite positive inputs.
  const double relaxation_fraction = dt > 0. ? 1./(1.+c_.relaxation_time_s/dt) : 0.;
  const M5 effective_stiffness = (1.-relaxation_fraction)*c_.stiffness;
  auto finish = [&](const V5& u, const V5& body, double fraction) {
    const V5 displacement = dt*u;
    result.q_new = q+displacement;
    // If the finite SO(3) check scales the step, scale the CENTER step by the
    // same fraction. Updating a from the already-scaled q alone is not this QP.
    const V5 anchor_displacement = relaxation_fraction *
        (fraction*(q-anchor_before)+displacement);
    result.anchor_before = anchor_before;
    result.anchor_after = anchor_before+anchor_displacement;
    result.body_override = body;
    result.coordinate_velocity = u;
    const V5 before_error = q-anchor_before;
    const V5 after_error = result.q_new-result.anchor_after;
    result.storage_before_j = .5*before_error.dot(c_.stiffness*before_error);
    result.storage_after_j = .5*after_error.dot(c_.stiffness*after_error);
    result.reference_dissipation_j = dt > 0. ? (displacement.array().square()/c_.mobility.array()).sum()/dt : 0.;
    result.anchor_dissipation_j = dt > 0. ? c_.relaxation_time_s *
        anchor_displacement.dot(c_.stiffness*anchor_displacement)/dt : 0.;
    result.dissipation_j = result.reference_dissipation_j+result.anchor_dissipation_j;
    const V5 error_displacement = displacement-anchor_displacement;
    result.quadratic_remainder_j = .5*error_displacement.dot(c_.stiffness*error_displacement);
    result.sampled_generalized_work_j = Q.dot(displacement);
    result.certificate_margin_j = result.sampled_generalized_work_j -
        (result.storage_after_j-result.storage_before_j) - result.dissipation_j -
        result.quadratic_remainder_j;
    result.finite_step_fraction = fraction;
    result.box_violation = std::max(0., (result.q_new.cwiseAbs()-c_.correction_box).maxCoeff());
    result.body_speed_violation = std::max(0., (body.cwiseAbs()-c_.max_body_speed).maxCoeff());
    if (!result.q_new.allFinite() || !result.anchor_after.allFinite() || !body.allFinite() ||
        !std::isfinite(result.storage_before_j) || !std::isfinite(result.storage_after_j) ||
        !std::isfinite(result.certificate_margin_j) || !std::isfinite(result.dissipation_j) ||
        !std::isfinite(result.anchor_dissipation_j) || !std::isfinite(result.quadratic_remainder_j))
      throw std::runtime_error("nonfinite result; refusing reference update");
    return result;
  };
  if (dt == 0.) return finish(V5::Zero(), V5::Zero(), 1.);
  M5 H = c_.mobility.cwiseInverse().asDiagonal();
  H += dt*effective_stiffness;
  const V5 c = Q-effective_stiffness*(q-anchor_before);
  if (!H.allFinite() || !c.allFinite()) throw std::runtime_error("nonfinite optimization system");
  V5 u = H.partialPivLu().solve(c);
  const V5 lo = (-c_.correction_box-q)/dt;
  const V5 hi = (c_.correction_box-q)/dt;
  auto feasible = [&](const V5& v) {
    return v.allFinite() && (v-lo).minCoeff() >= -1e-10 &&
        (v-hi).maxCoeff() <= 1e-10 &&
        ((M*v).cwiseAbs()-c_.max_body_speed).maxCoeff() <= 1e-10;
  };
  if (feasible(u)) result.status = "free_proximal";
  else {
    const V5& s = c_.max_body_speed;
    M5 Hn = s.asDiagonal()*H*s.asDiagonal();
    std::vector<double> diagonal(5);
    for (int i=0; i<5; ++i) diagonal[i]=Hn(i,i);
    std::sort(diagonal.begin(),diagonal.end());
    const double norm = diagonal[2];
    if (!(norm > 0.) || !std::isfinite(norm)) throw std::runtime_error("invalid QP scale");
    Hn /= norm;
    const V5 cn = c.cwiseProduct(s)/norm;
    const M5 C = s.cwiseInverse().asDiagonal()*M*s.asDiagonal();
    Eigen::MatrixXd G(20,5);
    G << C, -C, M5::Identity(), -M5::Identity();
    Eigen::VectorXd b(20);
    b << Eigen::VectorXd::Ones(10), hi.cwiseQuotient(s), -lo.cwiseQuotient(s);
    if (!Hn.allFinite() || !cn.allFinite() || !G.allFinite() || !b.allFinite())
      throw std::runtime_error("nonfinite normalized QP");
    const QpResult qp = active_qp(Hn, cn, G, b);
    result.status = "constrained_proximal";
    result.solver_success = qp.success;
    result.iterations = qp.iterations;
    result.kkt = qp.residual;
    if (!qp.success) return finish(V5::Zero(), V5::Zero(), 0.);
    u = qp.x.cwiseProduct(s);
  }
  if (!feasible(u)) {
    result.status = "infeasible_hold";
    result.solver_success = false;
    return finish(V5::Zero(), V5::Zero(), 0.);
  }
  double alpha = 1.;
  const Eigen::Matrix3d Rc = exp_so3(q.tail<3>());
  for (int i=0; i<24; ++i) {
    const V5 updated = q+dt*alpha*u;
    V5 body;
    body.head<2>() = invA*(alpha*u.head<2>());
    body.tail<3>() = log_so3(Rc.transpose()*exp_so3(updated.tail<3>()))/dt;
    const double ratio = body.cwiseAbs().cwiseQuotient(c_.max_body_speed).maxCoeff();
    if (ratio <= 1.+1e-11) {
      Result candidate = finish(alpha*u, body, alpha);
      if (candidate.certificate_margin_j < -1e-12) {
        result.status = "certificate_failure_hold";
        result.solver_success = false;
        return finish(V5::Zero(), V5::Zero(), 0.);
      }
      anchor_center_ = candidate.anchor_after;
      return candidate;
    }
    alpha *= std::min(.999999999, (1.-1e-10)/ratio);
  }
  result.status = "finite_rate_hold";
  result.solver_success = false;
  return finish(V5::Zero(), V5::Zero(), 0.);
}
}  // namespace capture_research
