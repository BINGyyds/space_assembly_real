#include "space_assembly_estimation/symmetric_cmr.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <Eigen/Eigenvalues>
#include <Eigen/LU>

namespace space_assembly_estimation {
namespace contact_field {
namespace {

constexpr double kPi = 3.14159265358979323846;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

// Rotation-vector conversions through unit quaternions, as in SciPy.
Eigen::Matrix3d rotationFromRotvec(const Eigen::Vector3d &rotvec) {
  const double angle = rotvec.norm();
  const double angle_sq = angle * angle;
  const double scale = angle <= 1e-3 ? 0.5 - angle_sq / 48.0 + angle_sq * angle_sq / 3840.0
                                     : std::sin(0.5 * angle) / angle;
  const double x = scale * rotvec.x();
  const double y = scale * rotvec.y();
  const double z = scale * rotvec.z();
  const double w = std::cos(0.5 * angle);
  Eigen::Matrix3d m;
  m << x * x - y * y - z * z + w * w, 2.0 * (x * y - z * w), 2.0 * (x * z + y * w),
      2.0 * (x * y + z * w), -x * x + y * y - z * z + w * w, 2.0 * (y * z - x * w),
      2.0 * (x * z - y * w), 2.0 * (y * z + x * w), -x * x - y * y + z * z + w * w;
  return m;
}

Eigen::Vector3d rotvecFromRotation(const Eigen::Matrix3d &m) {
  const double trace = m.trace();
  const double decision[4] = {m(0, 0), m(1, 1), m(2, 2), trace};
  const int choice = static_cast<int>(std::max_element(decision, decision + 4) - decision);
  double q[4];
  if (choice != 3) {
    const int i = choice;
    const int j = (i + 1) % 3;
    const int k = (j + 1) % 3;
    q[i] = 1.0 - trace + 2.0 * m(i, i);
    q[j] = m(j, i) + m(i, j);
    q[k] = m(k, i) + m(i, k);
    q[3] = m(k, j) - m(j, k);
  } else {
    q[0] = m(2, 1) - m(1, 2);
    q[1] = m(0, 2) - m(2, 0);
    q[2] = m(1, 0) - m(0, 1);
    q[3] = 1.0 + trace;
  }
  const double norm = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
  Eigen::Vector3d vector(q[0] / norm, q[1] / norm, q[2] / norm);
  double w = q[3] / norm;
  if (w < 0.0) {
    vector = -vector;
    w = -w;
  }
  const double angle = 2.0 * std::atan2(vector.norm(), w);
  const double angle_sq = angle * angle;
  const double scale = angle <= 1e-3 ? 2.0 + angle_sq / 12.0 + 7.0 * angle_sq * angle_sq / 2880.0
                                     : angle / std::sin(0.5 * angle);
  return scale * vector;
}

Eigen::Matrix4d rigidInverse(const Eigen::Matrix4d &transform) {
  Eigen::Matrix4d inverse = Eigen::Matrix4d::Identity();
  inverse.block<3, 3>(0, 0) = transform.block<3, 3>(0, 0).transpose();
  inverse.block<3, 1>(0, 3) = -inverse.block<3, 3>(0, 0) * transform.block<3, 1>(0, 3);
  return inverse;
}

// Unit normal of the K60 neighbourhood: eigenvector of the smallest covariance eigenvalue.
Vector6d pcaNormal(const KdTree<6> &tree, const double *query,
                   std::vector<KdTree<6>::Neighbor> *neighbors) {
  tree.nearest(query, kNeighbors, neighbors);
  Vector6d mean = Vector6d::Zero();
  for (const auto &neighbor : *neighbors) mean += Eigen::Map<const Vector6d>(tree.point(neighbor.index));
  mean /= static_cast<double>(neighbors->size());
  Matrix6d covariance = Matrix6d::Zero();
  for (const auto &neighbor : *neighbors) {
    const Vector6d z = Eigen::Map<const Vector6d>(tree.point(neighbor.index)) - mean;
    covariance.noalias() += z * z.transpose();
  }
  covariance /= static_cast<double>(neighbors->size() - 1U);
  const Eigen::SelfAdjointEigenSolver<Matrix6d> solver(covariance);
  return solver.eigenvectors().col(0);
}

// Iterative mean on SE(3) with the CMR logarithm and exponential.
Eigen::Matrix4d groupMean(const TransformVector &transforms) {
  Vector6d sum = Vector6d::Zero();
  for (const Eigen::Matrix4d &transform : transforms) sum += cmrLog(transform);
  Eigen::Matrix4d mean = cmrExp(sum / static_cast<double>(transforms.size()));
  for (int iteration = 0; iteration < 20; ++iteration) {
    const Eigen::Matrix4d inverse = mean.inverse();
    Vector6d delta = Vector6d::Zero();
    for (const Eigen::Matrix4d &transform : transforms) delta += cmrLog(inverse * transform);
    delta /= static_cast<double>(transforms.size());
    mean = mean * cmrExp(delta);
    if (delta.cwiseAbs().maxCoeff() < 1e-11) break;
  }
  return mean;
}

} // namespace

Eigen::Matrix4d cmrGroupMean(const TransformVector &transforms) { return groupMean(transforms); }

CmrMeanResult solveCmrMean(const SymmetricCmr &cmr, const TransformVector &observations_base_male,
                           const TransformVector &starts_base_target) {
  if (starts_base_target.empty()) throw std::runtime_error("CMR mean needs at least one start");
  CmrMeanResult result;
  const Eigen::Matrix4d anchor_inverse = starts_base_target.front().inverse();
  TransformVector relative;
  for (const Eigen::Matrix4d &start : starts_base_target) {
    const CmrResult solved = cmr.solve(observations_base_male, start);
    if (!solved.estimate_base_target.allFinite()) throw std::runtime_error("a CMR start returned a nonfinite target");
    result.estimates.push_back(solved.estimate_base_target);
    result.iterations.push_back(solved.history.size());
    relative.push_back(anchor_inverse * solved.estimate_base_target);
  }
  const Eigen::Matrix4d mean = groupMean(relative);
  Vector6d residual = Vector6d::Zero();
  for (const Eigen::Matrix4d &estimate : relative) residual += cmrLog(mean.inverse() * estimate);
  residual /= static_cast<double>(relative.size());
  if (residual.cwiseAbs().maxCoeff() > 1e-8) throw std::runtime_error("CMR SE(3) mean did not converge");
  result.estimate_base_target = starts_base_target.front() * mean;
  return result;
}

Eigen::Matrix4d cmrExp(const Vector6d &tangent) {
  const Eigen::Vector3d v = tangent.head<3>();
  const Eigen::Vector3d w = tangent.tail<3>();
  const double theta = w.norm();
  const double theta_sq = theta * theta;
  const bool small = theta < 1e-5;
  const double a = small ? 0.5 - theta_sq / 24.0 + theta_sq * theta_sq / 720.0
                         : (1.0 - std::cos(theta)) / theta_sq;
  const double b = small ? 1.0 / 6.0 - theta_sq / 120.0 + theta_sq * theta_sq / 5040.0
                         : (theta - std::sin(theta)) / (theta * theta_sq);
  Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
  transform.block<3, 3>(0, 0) = rotationFromRotvec(w);
  transform.block<3, 1>(0, 3) = v + a * w.cross(v) + b * w.cross(w.cross(v));
  return transform;
}

Vector6d cmrLog(const Eigen::Matrix4d &transform) {
  const Eigen::Vector3d w = rotvecFromRotation(transform.block<3, 3>(0, 0));
  const Eigen::Vector3d p = transform.block<3, 1>(0, 3);
  const double theta = w.norm();
  const double theta_sq = theta * theta;
  const double c = theta < 1e-5 ? 1.0 / 12.0 + theta_sq / 720.0 + theta_sq * theta_sq / 30240.0
                                : (1.0 - theta / (2.0 * std::tan(0.5 * theta))) / theta_sq;
  Vector6d tangent;
  tangent.head<3>() = p - 0.5 * w.cross(p) + c * w.cross(w.cross(p));
  tangent.tail<3>() = w;
  return tangent;
}

SymmetricCmr::SymmetricCmr(const ContactFieldModel &model) : model_(model) {
  const std::vector<double> &reference = model_.manifoldFeatures();
  const std::size_t count = reference.size() / 6U;
  offline_normals_.resize(reference.size());
  std::vector<KdTree<6>::Neighbor> neighbors;
  for (std::size_t i = 0; i < count; ++i) {
    const Vector6d normal = pcaNormal(model_.manifoldTree(), reference.data() + 6U * i, &neighbors);
    std::copy(normal.data(), normal.data() + 6, offline_normals_.begin() + 6U * i);
  }
}

CmrResult SymmetricCmr::solve(const TransformVector &observations, const Eigen::Matrix4d &prior) const {
  if (observations.size() < kNeighbors) {
    throw std::runtime_error("K60 requires at least 60 observations");
  }
  const std::vector<double> &reference = model_.manifoldFeatures();
  const Vector6d &scale = model_.featureScale();
  const std::size_t count = observations.size();
  CmrResult result;
  Eigen::Matrix4d target = prior;
  std::vector<KdTree<6>::Neighbor> neighbors;
  TransformVector candidates(count);
  for (int iteration = 0; iteration < kCmrIterations; ++iteration) {
    const FeatureMatrix q = model_.features(target, observations);
    const KdTree<6> online(std::vector<double>(q.data(), q.data() + q.size()));
    const Eigen::Matrix4d target_inverse = target.inverse();
    for (std::size_t i = 0; i < count; ++i) {
      const Vector6d qi = q.row(static_cast<Eigen::Index>(i)).transpose();
      model_.manifoldTree().nearest(qi.data(), 1U, &neighbors);
      const std::size_t nearest = neighbors.front().index;
      const Eigen::Map<const Vector6d> stored(reference.data() + 6U * nearest);
      const Eigen::Map<const Vector6d> offline_normal(offline_normals_.data() + 6U * nearest);
      const Vector6d online_normal = pcaNormal(online, qi.data(), &neighbors);
      const Vector6d difference = qi - stored;
      const Vector6d projection = 0.5 * (difference.dot(offline_normal) * offline_normal +
                                         difference.dot(online_normal) * online_normal);
      // Current target-frame pose and its projection onto the contact manifold.
      const Eigen::Matrix4d current = target_inverse * observations[i];
      const Eigen::Matrix4d projected = cmrExp((qi - projection).cwiseProduct(scale));
      // U^-1 X = X_new, hence U = X X_new^-1, all in the current target frame.
      candidates[i] = current * rigidInverse(projected);
    }
    Vector6d delta = cmrLog(groupMean(candidates));
    const double translation = delta.head<3>().norm();
    if (translation > 0.003) delta.head<3>() *= 0.003 / translation;
    const double rotation = delta.tail<3>().norm();
    const double rotation_cap = kPi / 180.0;
    if (rotation > rotation_cap) delta.tail<3>() *= rotation_cap / rotation;
    target = target * cmrExp(delta);
    CmrIteration record;
    record.iteration = iteration;
    record.step_translation = delta.head<3>().norm();
    record.step_rotation = delta.tail<3>().norm();
    result.history.push_back(record);
    if (record.step_translation <= 1e-6 && record.step_rotation <= 0.01 * kPi / 180.0) break;
  }
  result.estimate_base_target = target;
  return result;
}

} // namespace contact_field
} // namespace space_assembly_estimation
