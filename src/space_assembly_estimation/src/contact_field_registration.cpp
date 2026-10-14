#include "space_assembly_estimation/contact_field_registration.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>

#include <Eigen/LU>
#include <Eigen/SVD>

namespace space_assembly_estimation {
namespace contact_field {
namespace {

namespace lie = space_assembly_common::lie_group;

constexpr double kPi = 3.14159265358979323846;
constexpr double kSe3Tolerance = 1e-8;
constexpr double kHuberTransition = 0.1;
constexpr std::size_t kMinimumUsable = 20U;

double degrees(double value) { return value * (kPi / 180.0); }

Vector6d finiteDifferenceSteps() {
  Vector6d steps;
  steps << 1e-5, 1e-5, 1e-5, 1e-4, 1e-4, 1e-4;
  return steps;
}

// Residual state of every observation at one target estimate.
struct ResidualState {
  Eigen::VectorXd residual;
  Eigen::Matrix<double, Eigen::Dynamic, 5, Eigen::RowMajor> gradient;
  Eigen::VectorXd weights;
  std::vector<FieldValue> values;
  double loss = 0.0;
};

ResidualState residualState(const ContactFieldModel &model, const TransformVector &observations,
                            const Eigen::Matrix4d &target) {
  const FeatureMatrix q = model.features(target, observations);
  const Eigen::Index count = q.rows();
  ResidualState state;
  state.residual.resize(count);
  state.gradient.resize(count, 5);
  state.weights.resize(count);
  state.values.resize(static_cast<std::size_t>(count));
  double loss = 0.0;
  for (Eigen::Index i = 0; i < count; ++i) {
    Vector5d x;
    for (int j = 0; j < 5; ++j) x[j] = q(i, kPlaneAxes[static_cast<std::size_t>(j)]);
    const FieldValue value = model.evaluate(x);
    const double residual = q(i, 2) - value.height;
    // The all-observation contract refuses to drop or invent residuals.
    if (!std::isfinite(residual) || !value.gradient.allFinite()) {
      throw std::runtime_error("All-observation mode refuses to drop invalid queries");
    }
    state.values[static_cast<std::size_t>(i)] = value;
    state.residual[i] = residual;
    state.gradient.row(i) = value.gradient.transpose();
    const double magnitude = std::abs(residual);
    state.weights[i] = std::min(1.0, kHuberTransition / std::max(magnitude, 1e-12));
    loss += magnitude <= kHuberTransition ? 0.5 * magnitude * magnitude
                                          : kHuberTransition * (magnitude - 0.05);
  }
  if (static_cast<std::size_t>(count) < kMinimumUsable) {
    throw std::runtime_error("Fewer than 20 usable model queries; no invented residuals");
  }
  state.weights /= std::max(state.weights.sum(), 1e-12);
  state.loss = loss / static_cast<double>(count);
  return state;
}

// d residual / d right twist of the target, by central differences.
Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::RowMajor>
residualJacobian(const ContactFieldModel &model, const TransformVector &observations,
                 const Eigen::Matrix4d &target, const ResidualState &state) {
  const Vector6d steps = finiteDifferenceSteps();
  Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::RowMajor> jacobian(state.residual.size(), 6);
  for (int j = 0; j < 6; ++j) {
    Vector6d delta = Vector6d::Zero();
    delta[j] = steps[j];
    const FeatureMatrix plus = model.features(target * lie::expTransform(delta), observations);
    const FeatureMatrix minus = model.features(target * lie::expTransform(-delta), observations);
    const FeatureMatrix dq = (plus - minus) / (2.0 * steps[j]);
    for (Eigen::Index i = 0; i < dq.rows(); ++i) {
      double slope_term = 0.0;
      for (int k = 0; k < 5; ++k) slope_term += state.gradient(i, k) * dq(i, kPlaneAxes[static_cast<std::size_t>(k)]);
      jacobian(i, j) = dq(i, 2) - slope_term;
    }
  }
  return jacobian;
}

struct DampedStep {
  Vector6d update = Vector6d::Zero();
  int rank = 0;
  double condition = std::numeric_limits<double>::infinity();
};

// One damped least-squares update in dimensionless parameters via the SVD.
DampedStep solveScaledDamped(const Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::RowMajor> &jacobian,
                             const Eigen::VectorXd &residual, const Eigen::VectorXd &weights,
                             const Vector6d &scales, double damping) {
  const Eigen::VectorXd root = weights.cwiseSqrt();
  const Eigen::MatrixXd weighted_jacobian = root.asDiagonal() * (jacobian * scales.asDiagonal());
  const Eigen::VectorXd weighted_residual = root.cwiseProduct(residual);
  if (!weighted_jacobian.allFinite() || !weighted_residual.allFinite()) {
    throw std::runtime_error("weighted least squares contains nonfinite values");
  }
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(weighted_jacobian, Eigen::ComputeThinU | Eigen::ComputeThinV);
  const Eigen::VectorXd singular = svd.singularValues();
  DampedStep step;
  if (singular.size() == 0 || singular[0] <= 0.0) return step;
  const double threshold = 1e-6 * singular[0];
  Eigen::VectorXd factors = Eigen::VectorXd::Zero(singular.size());
  for (Eigen::Index i = 0; i < singular.size(); ++i) {
    if (singular[i] > threshold) {
      factors[i] = singular[i] / (singular[i] * singular[i] + damping);
      ++step.rank;
    }
  }
  const Eigen::VectorXd dimensionless =
      -svd.matrixV() * factors.cwiseProduct(svd.matrixU().transpose() * weighted_residual);
  step.update = scales.cwiseProduct(dimensionless);
  if (step.rank >= 2) step.condition = singular[0] / singular[step.rank - 1];
  return step;
}

void limitNorm(Eigen::Ref<Eigen::Vector3d> vector, double limit) {
  const double norm = vector.norm();
  if (norm > limit) vector *= limit / norm;
}

double meanRadius(const ResidualState &state) {
  double sum = 0.0;
  for (const FieldValue &value : state.values) sum += value.radius;
  return sum / static_cast<double>(state.values.size());
}

double median(std::vector<double> values) {
  std::sort(values.begin(), values.end());
  const std::size_t middle = values.size() / 2U;
  return values.size() % 2U ? values[middle] : 0.5 * (values[middle - 1U] + values[middle]);
}

void requireInformationPose(const Eigen::Matrix4d &pose, const std::string &label) {
  const Eigen::Matrix3d rotation = pose.block<3, 3>(0, 0);
  if (!pose.allFinite() || (pose.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).cwiseAbs().maxCoeff() > 1e-10 ||
      (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() > 1e-8 ||
      rotation.determinant() < 0.0) {
    throw std::runtime_error(label + ": proper finite SE(3) pose required");
  }
}

} // namespace

void requireSe3(const Eigen::Matrix4d &transform, const std::string &label) {
  if (!transform.allFinite()) throw std::runtime_error(label + ": nonfinite entries");
  if ((transform.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).cwiseAbs().maxCoeff() > kSe3Tolerance) {
    throw std::runtime_error(label + ": invalid homogeneous row");
  }
  const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
  if ((rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() > kSe3Tolerance ||
      std::abs(rotation.determinant() - 1.0) > kSe3Tolerance) {
    throw std::runtime_error(label + ": rotation is not SO(3)");
  }
}

ObservationGate validateObservations(const TransformVector &observations) {
  if (observations.size() < kMinObservations || observations.size() > kMaxObservations) {
    throw std::runtime_error("Need 100--10000 selected observations");
  }
  for (const Eigen::Matrix4d &observation : observations) requireSe3(observation, "observations_base_male");
  // This gate does not thin or reweight the frozen observation sequence.
  std::set<std::array<double, 16>> distinct;
  for (const Eigen::Matrix4d &observation : observations) {
    std::array<double, 16> key{};
    for (int i = 0; i < 16; ++i) key[static_cast<std::size_t>(i)] = observation(i / 4, i % 4);
    distinct.insert(key);
  }
  ObservationGate gate;
  gate.distinct = distinct.size();
  if (gate.distinct < kMinObservations) {
    throw std::runtime_error("Fewer than 100 distinct observation matrices");
  }
  const Eigen::Matrix4d first_inverse = observations.front().inverse();
  for (const Eigen::Matrix4d &observation : observations) {
    const Vector6d delta = lie::logTransform(first_inverse * observation);
    if (!delta.allFinite()) throw std::runtime_error("Nonfinite observation coverage in SE(3)");
    gate.translation_coverage = std::max(gate.translation_coverage, delta.head<3>().norm());
    gate.rotation_coverage = std::max(gate.rotation_coverage, delta.tail<3>().norm());
  }
  if (gate.translation_coverage < 0.005 || gate.rotation_coverage < degrees(2.0)) {
    throw std::runtime_error("Input coverage below the current hardware 5 mm / 2 degree gate");
  }
  return gate;
}

PcfResult estimatePcf(const ContactFieldModel &model, const TransformVector &observations,
                      const Eigen::Matrix4d &prior) {
  Vector6d scales;
  scales << 0.002, 0.002, 0.002, degrees(1.0), degrees(1.0), degrees(1.0);
  PcfResult result;
  Eigen::Matrix4d estimate = prior;
  double damping = 0.005;
  ResidualState state = residualState(model, observations, estimate);
  for (int iteration = 0; iteration < kPcfIterations; ++iteration) {
    const auto jacobian = residualJacobian(model, observations, estimate, state);
    const double previous_loss = state.loss;
    bool accepted = false;
    DampedStep step;
    for (int trial = 0; trial < 6; ++trial) {
      step = solveScaledDamped(jacobian, state.residual, state.weights, scales, damping);
      limitNorm(step.update.head<3>(), 0.003);
      limitNorm(step.update.tail<3>(), degrees(1.0));
      const Eigen::Matrix4d candidate = estimate * lie::expTransform(step.update);
      ResidualState next = residualState(model, observations, candidate);
      if (next.loss < state.loss) {
        estimate = candidate;
        state = std::move(next);
        damping = std::max(damping * 0.3, 1e-12);
        accepted = true;
        break;
      }
      damping *= 10.0;
    }
    PcfIteration record;
    record.iteration = iteration;
    record.loss = state.loss;
    record.accepted = accepted;
    record.rank = step.rank;
    record.condition = step.condition;
    record.used = observations.size();
    record.mean_neighborhood_radius = meanRadius(state);
    result.history.push_back(record);
    const bool small_step = step.update.head<3>().norm() < 1e-6 && step.update.tail<3>().norm() < degrees(0.01);
    if (!accepted || small_step || (previous_loss - state.loss) / std::max(previous_loss, 1e-12) < 1e-5) {
      break;
    }
  }
  result.estimate_base_target = estimate;
  return result;
}

Eigen::Matrix<double, 6, 1> informationParameterScale() {
  Eigen::Matrix<double, 6, 1> scale;
  scale << 0.001, 0.001, 0.001, degrees(1.0), degrees(1.0), degrees(1.0);
  return scale;
}

Information extractInformation(const ContactFieldModel &model, const TransformVector &observations,
                               const Eigen::Matrix4d &target) {
  requireInformationPose(target, "information target");
  if (observations.size() < kMinimumUsable) {
    throw std::runtime_error("single60 all-observation contract requires at least 20 observations");
  }
  for (const Eigen::Matrix4d &observation : observations) requireInformationPose(observation, "observation");
  // Freeze K60 membership, local planes, H and the Huber weights at the target.
  const ResidualState state = residualState(model, observations, target);
  Information info;
  info.observations = observations.size();
  info.residual = state.residual;
  info.weights = state.weights;
  info.jacobian = residualJacobian(model, observations, target, state);
  const Eigen::Matrix<double, 6, 6> raw =
      info.jacobian.transpose() * info.weights.asDiagonal() * info.jacobian;
  info.information = 0.5 * (raw + raw.transpose());
  if (!info.information.allFinite()) throw std::runtime_error("Nonfinite information");
  const Eigen::MatrixXd scaled =
      info.weights.cwiseSqrt().asDiagonal() * (info.jacobian * informationParameterScale().asDiagonal());
  info.scaled_singular_values = Eigen::JacobiSVD<Eigen::MatrixXd>(scaled).singularValues();
  if (info.scaled_singular_values[0] > 0.0) {
    for (int i = 0; i < 6; ++i) {
      if (info.scaled_singular_values[i] > info.scaled_singular_values[0] * 1e-6) ++info.scaled_rank;
    }
  }
  std::vector<double> eligible;
  std::vector<double> radii;
  std::size_t above = 0U;
  for (const FieldValue &value : state.values) {
    if (value.local_valid) ++info.local_valid_count;
    eligible.push_back(static_cast<double>(value.eligible));
    radii.push_back(value.radius);
    if (value.radius > 1.5) ++above;
  }
  info.eligible_min = static_cast<std::size_t>(*std::min_element(eligible.begin(), eligible.end()));
  info.eligible_median = median(eligible);
  info.radius_max = *std::max_element(radii.begin(), radii.end());
  info.radius_median = median(radii);
  info.fraction_radius_above_1_5 = static_cast<double>(above) / static_cast<double>(radii.size());
  info.weight_effective_count = 1.0 / info.weights.squaredNorm();
  info.residual_rms = std::sqrt(info.residual.squaredNorm() / static_cast<double>(info.residual.size()));
  return info;
}

} // namespace contact_field
} // namespace space_assembly_estimation
