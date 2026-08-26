#include "space_assembly_estimation/registration.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <numeric>
#include <stdexcept>
#include <unordered_set>

#include <Eigen/Eigenvalues>
#include <Eigen/SVD>

namespace space_assembly_estimation {
namespace {

namespace lie = space_assembly_common::lie_group;

constexpr double kCoordinateResolution = 1.0e-9;

using CoordinateKey = std::array<std::int64_t, lie::kTaskDof>;
using Vector5d = Eigen::Matrix<double, 5, 1>;
using FeatureVector =
    std::vector<lie::Vector6d, Eigen::aligned_allocator<lie::Vector6d>>;

struct LocalNormalState {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  FeatureVector features;
  FeatureVector centers;
  FeatureVector normals;
  Eigen::VectorXd residuals;
  Eigen::VectorXd eigenvalue_ratios;
  Eigen::VectorXd knn_distances;
  Eigen::VectorXd weights;
  std::vector<unsigned char> quality_mask;
  std::vector<unsigned char> inlier_mask;
  double robust_loss = std::numeric_limits<double>::infinity();
};

struct CoordinateKeyHash {
  std::size_t operator()(const CoordinateKey &key) const noexcept {
    std::size_t seed = 0U;
    for (const std::int64_t value : key) {
      seed ^= std::hash<std::int64_t>{}(value) + 0x9e3779b9U + (seed << 6U) +
              (seed >> 2U);
    }
    return seed;
  }
};

CoordinateKey coordinateKey(const Eigen::Matrix4d &transform) {
  const lie::Vector6d coordinates = lie::logTransform(transform);
  CoordinateKey key{};
  for (Eigen::Index axis = 0; axis < coordinates.size(); ++axis) {
    key[static_cast<std::size_t>(axis)] = static_cast<std::int64_t>(
        std::llround(coordinates[axis] / kCoordinateResolution));
  }
  return key;
}

Eigen::Matrix4d meanTransform(const TransformVector &transforms) {
  Eigen::Vector3d mean_translation = Eigen::Vector3d::Zero();
  Eigen::Vector3d mean_rotation = Eigen::Vector3d::Zero();
  for (const Eigen::Matrix4d &transform : transforms) {
    mean_translation += transform.block<3, 1>(0, 3);
    mean_rotation += lie::logRotation(transform.block<3, 3>(0, 0));
  }
  const double inverse_count = 1.0 / static_cast<double>(transforms.size());
  Eigen::Matrix4d mean = Eigen::Matrix4d::Identity();
  mean.block<3, 1>(0, 3) = inverse_count * mean_translation;
  mean.block<3, 3>(0, 0) = lie::expRotation(inverse_count * mean_rotation);
  return mean;
}

void limitNorm(Eigen::VectorBlock<lie::Vector6d, 3> vector, double limit) {
  const double norm = vector.norm();
  if (limit > 0.0 && norm > limit) {
    vector *= limit / norm;
  }
}

std::size_t countMask(const std::vector<unsigned char> &mask) {
  return static_cast<std::size_t>(
      std::count(mask.begin(), mask.end(), static_cast<unsigned char>(1U)));
}

double quantile(std::vector<double> values, double probability) {
  if (values.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  std::sort(values.begin(), values.end());
  const double position = probability * static_cast<double>(values.size() - 1U);
  const std::size_t lower = static_cast<std::size_t>(std::floor(position));
  const std::size_t upper = static_cast<std::size_t>(std::ceil(position));
  const double fraction = position - static_cast<double>(lower);
  return values[lower] + fraction * (values[upper] - values[lower]);
}

double median(const Eigen::VectorXd &values) {
  std::vector<double> finite;
  finite.reserve(static_cast<std::size_t>(values.size()));
  for (Eigen::Index index = 0; index < values.size(); ++index) {
    if (std::isfinite(values[index])) {
      finite.push_back(values[index]);
    }
  }
  return quantile(std::move(finite), 0.5);
}

double huberLoss(double residual, double delta) {
  const double magnitude = std::abs(residual);
  return magnitude <= delta ? 0.5 * magnitude * magnitude
                            : delta * (magnitude - 0.5 * delta);
}

void validateLocalNormalOptions(const LocalNormalRegistrationOptions &options,
                                std::size_t manifold_size) {
  const bool invalid_positive =
      !std::isfinite(options.huber_delta) || options.huber_delta <= 0.0 ||
      !std::isfinite(options.damping) || options.damping <= 0.0 ||
      options.iterations == 0U || !std::isfinite(options.translation_fd_step) ||
      options.translation_fd_step <= 0.0 ||
      !std::isfinite(options.rotation_fd_step) ||
      options.rotation_fd_step <= 0.0 ||
      !std::isfinite(options.max_translation_step) ||
      options.max_translation_step <= 0.0 ||
      !std::isfinite(options.max_rotation_step) ||
      options.max_rotation_step <= 0.0 ||
      !std::isfinite(options.translation_parameter_scale) ||
      options.translation_parameter_scale <= 0.0 ||
      !std::isfinite(options.rotation_parameter_scale) ||
      options.rotation_parameter_scale <= 0.0 ||
      !std::isfinite(options.max_knn_distance) ||
      options.max_knn_distance <= 0.0 || options.max_lm_trials == 0U ||
      !std::isfinite(options.damping_increase_factor) ||
      options.damping_increase_factor <= 1.0 ||
      !std::isfinite(options.damping_decrease_factor) ||
      options.damping_decrease_factor <= 0.0 ||
      options.damping_decrease_factor >= 1.0 ||
      !std::isfinite(options.relative_loss_tolerance) ||
      options.relative_loss_tolerance <= 0.0 ||
      !std::isfinite(options.translation_tolerance) ||
      options.translation_tolerance <= 0.0 ||
      !std::isfinite(options.rotation_tolerance) ||
      options.rotation_tolerance <= 0.0;
  if (invalid_positive || options.knn_neighbors < 3U ||
      options.knn_neighbors > manifold_size ||
      !std::isfinite(options.trim_fraction) || options.trim_fraction < 0.0 ||
      options.trim_fraction >= 1.0 ||
      !std::isfinite(options.max_eigenvalue_ratio) ||
      options.max_eigenvalue_ratio <= 0.0 ||
      options.max_eigenvalue_ratio >= 1.0 ||
      options.min_quality_observations < 5U ||
      !std::isfinite(options.svd_relative_cutoff) ||
      options.svd_relative_cutoff <= 0.0 ||
      options.svd_relative_cutoff >= 1.0) {
    throw std::runtime_error("local-normal registration options are invalid");
  }
}

FeatureVector
normalizedObservationFeatures(const Eigen::Matrix4d &transform_base_female,
                              const TransformVector &observations_base_male,
                              const ContactManifold &manifold) {
  const Eigen::Matrix4d transform_female_base = transform_base_female.inverse();
  FeatureVector features;
  features.reserve(observations_base_male.size());
  for (const Eigen::Matrix4d &observation : observations_base_male) {
    features.push_back(
        manifold.normalizedFeature(transform_female_base * observation));
  }
  return features;
}

LocalNormalState
localNormalState(const Eigen::Matrix4d &transform_base_female,
                 const TransformVector &observations_base_male,
                 const ContactManifold &manifold,
                 const LocalNormalRegistrationOptions &options) {
  LocalNormalState state;
  const std::size_t count = observations_base_male.size();
  state.features = normalizedObservationFeatures(
      transform_base_female, observations_base_male, manifold);
  state.centers.resize(count, lie::Vector6d::Zero());
  state.normals.resize(count, lie::Vector6d::Zero());
  state.residuals =
      Eigen::VectorXd::Constant(static_cast<Eigen::Index>(count),
                                std::numeric_limits<double>::quiet_NaN());
  state.eigenvalue_ratios = state.residuals;
  state.knn_distances = state.residuals;
  state.weights = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(count));
  state.quality_mask.assign(count, 0U);
  state.inlier_mask.assign(count, 0U);

  for (std::size_t index = 0U; index < count; ++index) {
    const auto neighbors =
        manifold.nearestNeighbors(state.features[index], options.knn_neighbors);
    lie::Vector6d center = lie::Vector6d::Zero();
    for (const ContactManifold::Neighbor &neighbor : neighbors) {
      center += manifold.normalizedFeature(neighbor.index);
    }
    center /= static_cast<double>(neighbors.size());
    Eigen::Matrix<double, lie::kTaskDof, lie::kTaskDof> covariance =
        Eigen::Matrix<double, lie::kTaskDof, lie::kTaskDof>::Zero();
    for (const ContactManifold::Neighbor &neighbor : neighbors) {
      const lie::Vector6d centered =
          manifold.normalizedFeature(neighbor.index) - center;
      covariance.noalias() += centered * centered.transpose();
    }
    covariance /= static_cast<double>(neighbors.size() - 1U);
    const Eigen::SelfAdjointEigenSolver<decltype(covariance)> solver(
        covariance);
    if (solver.info() != Eigen::Success) {
      continue;
    }
    const auto eigenvalues = solver.eigenvalues();
    const lie::Vector6d normal = solver.eigenvectors().col(0);
    const double eigenvalue_ratio =
        eigenvalues[0] / std::max(eigenvalues[1], 1.0e-12);
    const double knn_distance = neighbors.back().distance;
    const double residual = normal.dot(state.features[index] - center);

    state.centers[index] = center;
    state.normals[index] = normal;
    state.eigenvalue_ratios[static_cast<Eigen::Index>(index)] =
        eigenvalue_ratio;
    state.knn_distances[static_cast<Eigen::Index>(index)] = knn_distance;
    state.residuals[static_cast<Eigen::Index>(index)] = residual;
    if (std::isfinite(residual) && std::isfinite(eigenvalue_ratio) &&
        std::isfinite(knn_distance) &&
        eigenvalue_ratio <= options.max_eigenvalue_ratio &&
        knn_distance <= options.max_knn_distance) {
      state.quality_mask[index] = 1U;
    }
  }

  std::vector<double> quality_magnitudes;
  quality_magnitudes.reserve(countMask(state.quality_mask));
  for (std::size_t index = 0U; index < count; ++index) {
    if (state.quality_mask[index] != 0U) {
      quality_magnitudes.push_back(
          std::abs(state.residuals[static_cast<Eigen::Index>(index)]));
    }
  }
  const double trim_threshold =
      quality_magnitudes.empty()
          ? std::numeric_limits<double>::quiet_NaN()
          : quantile(quality_magnitudes, 1.0 - options.trim_fraction);
  double weight_sum = 0.0;
  for (std::size_t index = 0U; index < count; ++index) {
    const double residual = state.residuals[static_cast<Eigen::Index>(index)];
    if (state.quality_mask[index] == 0U ||
        std::abs(residual) > trim_threshold) {
      continue;
    }
    state.inlier_mask[index] = 1U;
    const double magnitude = std::abs(residual);
    const double weight =
        std::min(1.0, options.huber_delta / std::max(magnitude, 1.0e-12));
    state.weights[static_cast<Eigen::Index>(index)] = weight;
    weight_sum += weight;
  }
  if (weight_sum > 0.0) {
    state.weights /= weight_sum;
  }

  double loss_sum = 0.0;
  const std::size_t inlier_count = countMask(state.inlier_mask);
  for (std::size_t index = 0U; index < count; ++index) {
    if (state.inlier_mask[index] != 0U) {
      loss_sum += huberLoss(state.residuals[static_cast<Eigen::Index>(index)],
                            options.huber_delta);
    }
  }
  if (inlier_count > 0U) {
    state.robust_loss = loss_sum / static_cast<double>(inlier_count);
  }
  return state;
}

Eigen::Matrix4d rightUpdateFiveDof(const Eigen::Matrix4d &target,
                                   const Vector5d &update) {
  lie::Vector6d tangent;
  tangent << update[0], update[1], 0.0, update[2], update[3], update[4];
  return target * lie::expTransform(tangent);
}

void limitUpdate(Vector5d *update, double max_translation,
                 double max_rotation) {
  const double translation_norm = update->head<2>().norm();
  if (translation_norm > max_translation) {
    update->head<2>() *= max_translation / translation_norm;
  }
  const double rotation_norm = update->tail<3>().norm();
  if (rotation_norm > max_rotation) {
    update->tail<3>() *= max_rotation / rotation_norm;
  }
}

Vector5d solveScaledDampedLeastSquares(const Eigen::MatrixXd &jacobian,
                                       const Eigen::VectorXd &residuals,
                                       const Eigen::VectorXd &weights,
                                       const Vector5d &parameter_scales,
                                       double damping, double relative_cutoff,
                                       std::size_t *rank, double *condition) {
  const Eigen::VectorXd square_root_weights = weights.cwiseSqrt();
  Eigen::MatrixXd weighted_jacobian = jacobian * parameter_scales.asDiagonal();
  weighted_jacobian.array().colwise() *= square_root_weights.array();
  const Eigen::VectorXd weighted_residual =
      square_root_weights.array() * residuals.array();
  if (!weighted_jacobian.allFinite() || !weighted_residual.allFinite()) {
    throw std::runtime_error(
        "local-normal weighted least squares contains non-finite values");
  }

  const Eigen::JacobiSVD<Eigen::MatrixXd> decomposition(
      weighted_jacobian, Eigen::ComputeThinU | Eigen::ComputeThinV);
  const Eigen::VectorXd singular_values = decomposition.singularValues();
  *rank = 0U;
  *condition = std::numeric_limits<double>::infinity();
  if (singular_values.size() == 0 || singular_values[0] <= 0.0) {
    return Vector5d::Zero();
  }
  const double threshold = relative_cutoff * singular_values[0];
  Eigen::VectorXd factors = Eigen::VectorXd::Zero(singular_values.size());
  double smallest_observable = singular_values[0];
  for (Eigen::Index index = 0; index < singular_values.size(); ++index) {
    if (singular_values[index] > threshold) {
      ++(*rank);
      smallest_observable = singular_values[index];
      factors[index] =
          singular_values[index] /
          (singular_values[index] * singular_values[index] + damping);
    }
  }
  if (*rank >= 2U) {
    *condition = singular_values[0] / smallest_observable;
  }
  const Eigen::VectorXd projected =
      decomposition.matrixU().transpose() * weighted_residual;
  const Vector5d dimensionless_update =
      -decomposition.matrixV() * factors.cwiseProduct(projected);
  return parameter_scales.cwiseProduct(dimensionless_update);
}

void validateCorrectionOptions(const CorrectionOptions &options) {
  if (!std::isfinite(options.alpha) || options.alpha <= 0.0 ||
      options.alpha > 1.0 || !std::isfinite(options.max_translation) ||
      options.max_translation < 0.0 || !std::isfinite(options.max_rotation) ||
      options.max_rotation < 0.0) {
    throw std::runtime_error("contact manifold correction options are invalid");
  }
}

CorrectionResult
correctionFromRegistration(const Eigen::Matrix4d &current_transform_base_female,
                           const RegistrationResult &registration,
                           const CorrectionOptions &correction_options) {
  CorrectionResult result;
  result.registration = registration;
  result.estimated_transform_base_female =
      result.registration.transform_base_female;
  result.raw_delta = lie::logTransform(current_transform_base_female.inverse() *
                                       result.estimated_transform_base_female);
  lie::Vector6d limited_delta = result.raw_delta;
  // 接触流形只修正横向位置和姿态；插入轴 z 不参与目标位置修正。
  limited_delta.z() = 0.0;
  limitNorm(limited_delta.head<3>(), correction_options.max_translation);
  limitNorm(limited_delta.tail<3>(), correction_options.max_rotation);
  result.applied_delta = correction_options.alpha * limited_delta;
  result.corrected_transform_base_female =
      current_transform_base_female * lie::expTransform(result.applied_delta);
  return result;
}

} // namespace

TransformVector deduplicateObservations(const TransformVector &observations) {
  TransformVector unique;
  unique.reserve(observations.size());
  std::unordered_set<CoordinateKey, CoordinateKeyHash> seen;
  for (const Eigen::Matrix4d &observation : observations) {
    if (seen.insert(coordinateKey(observation)).second) {
      unique.push_back(observation);
    }
  }
  return unique;
}

TransformVector
filterObservationsByPoseChange(const TransformVector &observations,
                               double minimum_translation,
                               double minimum_rotation) {
  if (!std::isfinite(minimum_translation) || minimum_translation < 0.0 ||
      !std::isfinite(minimum_rotation) || minimum_rotation < 0.0 ||
      (minimum_translation == 0.0 && minimum_rotation == 0.0)) {
    throw std::runtime_error("observation pose-change thresholds are invalid");
  }
  TransformVector filtered;
  filtered.reserve(observations.size());
  for (const Eigen::Matrix4d &observation : observations) {
    if (filtered.empty()) {
      filtered.push_back(observation);
      continue;
    }
    const Eigen::Matrix4d delta = filtered.back().inverse() * observation;
    const double translation = delta.block<3, 1>(0, 3).norm();
    const double rotation = lie::logRotation(delta.block<3, 3>(0, 0)).norm();
    if (translation >= minimum_translation || rotation >= minimum_rotation) {
      filtered.push_back(observation);
    }
  }
  return filtered;
}

TransformVector selectTemporalObservations(const TransformVector &observations,
                                           std::size_t requested_count) {
  if (requested_count == 0U) {
    throw std::runtime_error("temporal selection count must be positive");
  }
  const TransformVector unique = deduplicateObservations(observations);
  if (unique.size() <= requested_count) {
    return unique;
  }

  TransformVector result;
  result.reserve(requested_count);
  if (requested_count == 1U) {
    result.push_back(unique[unique.size() / 2U]);
    return result;
  }
  const double last_index = static_cast<double>(unique.size() - 1U);
  const double last_output = static_cast<double>(requested_count - 1U);
  for (std::size_t index = 0U; index < requested_count; ++index) {
    const std::size_t source_index = static_cast<std::size_t>(
        std::llround(static_cast<double>(index) * last_index / last_output));
    result.push_back(unique[source_index]);
  }
  return result;
}

TransformVector selectCoverageObservations(const TransformVector &observations,
                                           std::size_t requested_count,
                                           double translation_scale,
                                           double rotation_scale) {
  if (requested_count == 0U || !std::isfinite(translation_scale) ||
      translation_scale <= 0.0 || !std::isfinite(rotation_scale) ||
      rotation_scale <= 0.0) {
    throw std::runtime_error("coverage selection options are invalid");
  }
  const TransformVector unique = deduplicateObservations(observations);
  if (unique.size() <= requested_count) {
    return unique;
  }

  using FeatureVector =
      std::vector<lie::Vector6d, Eigen::aligned_allocator<lie::Vector6d>>;
  FeatureVector features;
  features.reserve(unique.size());
  const Eigen::Matrix4d transform_first_base = unique.front().inverse();
  const lie::Vector6d scale =
      (lie::Vector6d() << translation_scale, translation_scale,
       translation_scale, rotation_scale, rotation_scale, rotation_scale)
          .finished();
  lie::Vector6d mean = lie::Vector6d::Zero();
  for (const Eigen::Matrix4d &observation : unique) {
    const lie::Vector6d feature =
        lie::logTransform(transform_first_base * observation)
            .cwiseQuotient(scale);
    features.push_back(feature);
    mean += feature;
  }
  mean /= static_cast<double>(features.size());

  std::vector<std::size_t> selected;
  selected.reserve(requested_count);
  std::size_t first_index = 0U;
  double first_distance = -1.0;
  for (std::size_t index = 0U; index < features.size(); ++index) {
    const double distance = (features[index] - mean).squaredNorm();
    if (distance > first_distance) {
      first_distance = distance;
      first_index = index;
    }
  }
  selected.push_back(first_index);

  std::vector<double> minimum_distance(features.size(), 0.0);
  for (std::size_t index = 0U; index < features.size(); ++index) {
    minimum_distance[index] =
        (features[index] - features[first_index]).squaredNorm();
  }
  while (selected.size() < requested_count) {
    const auto next =
        std::max_element(minimum_distance.begin(), minimum_distance.end());
    const std::size_t next_index =
        static_cast<std::size_t>(std::distance(minimum_distance.begin(), next));
    selected.push_back(next_index);
    *next = -1.0;
    for (std::size_t index = 0U; index < features.size(); ++index) {
      if (minimum_distance[index] < 0.0) {
        continue;
      }
      minimum_distance[index] =
          std::min(minimum_distance[index],
                   (features[index] - features[next_index]).squaredNorm());
    }
  }

  std::sort(selected.begin(), selected.end());
  TransformVector result;
  result.reserve(selected.size());
  for (const std::size_t index : selected) {
    result.push_back(unique[index]);
  }
  return result;
}

RegistrationResult
estimateFemalePose(const TransformVector &observations_base_male,
                   const Eigen::Matrix4d &initial_transform_base_female,
                   const ContactManifold &manifold,
                   const RegistrationOptions &options) {
  if (observations_base_male.empty()) {
    throw std::runtime_error("registration requires at least one observation");
  }
  if (manifold.size() == 0U || options.iterations == 0U) {
    throw std::runtime_error(
        "registration manifold and iteration count must be non-zero");
  }

  RegistrationResult result;
  result.transform_base_female = initial_transform_base_female;
  for (std::size_t iteration = 0U; iteration < options.iterations;
       ++iteration) {
    const Eigen::Matrix4d transform_female_base =
        result.transform_base_female.inverse();
    TransformVector update_candidates;
    update_candidates.reserve(observations_base_male.size());
    double distance_sum = 0.0;
    for (const Eigen::Matrix4d &observation : observations_base_male) {
      const Eigen::Matrix4d observed_female_male =
          transform_female_base * observation;
      const ContactManifold::Projection projection =
          manifold.project(observed_female_male);
      update_candidates.push_back(observed_female_male *
                                  projection.transform.inverse());
      distance_sum += projection.distance;
    }

    const Eigen::Matrix4d update = meanTransform(update_candidates);
    result.transform_base_female *= update;
    result.iterations = iteration + 1U;
    result.mean_projection_distance =
        distance_sum / static_cast<double>(observations_base_male.size());
    const double translation = update.block<3, 1>(0, 3).norm();
    const double rotation = lie::logRotation(update.block<3, 3>(0, 0)).norm();
    if (translation < options.translation_tolerance &&
        rotation < options.rotation_tolerance) {
      break;
    }
  }
  return result;
}

RegistrationResult estimateFemalePoseLocalNormal(
    const TransformVector &observations_base_male,
    const Eigen::Matrix4d &initial_transform_base_female,
    const ContactManifold &manifold,
    const LocalNormalRegistrationOptions &options) {
  if (observations_base_male.empty()) {
    throw std::runtime_error("registration requires at least one observation");
  }
  validateLocalNormalOptions(options, manifold.size());

  const Vector5d finite_difference_steps =
      (Vector5d() << options.translation_fd_step, options.translation_fd_step,
       options.rotation_fd_step, options.rotation_fd_step,
       options.rotation_fd_step)
          .finished();
  const Vector5d parameter_scales =
      (Vector5d() << options.translation_parameter_scale,
       options.translation_parameter_scale, options.rotation_parameter_scale,
       options.rotation_parameter_scale, options.rotation_parameter_scale)
          .finished();

  RegistrationResult result;
  result.backend = "local_normal";
  result.mean_projection_distance = std::numeric_limits<double>::quiet_NaN();
  result.transform_base_female = initial_transform_base_female;
  LocalNormalState state = localNormalState(
      result.transform_base_female, observations_base_male, manifold, options);
  result.robust_loss_initial = state.robust_loss;
  Eigen::Matrix4d best_target = result.transform_base_female;
  double best_loss = state.robust_loss;
  double damping = options.damping;

  for (std::size_t iteration = 0U; iteration < options.iterations;
       ++iteration) {
    result.iterations = iteration + 1U;
    if (countMask(state.inlier_mask) < options.min_quality_observations) {
      break;
    }

    Eigen::MatrixXd jacobian(observations_base_male.size(), 5);
    for (Eigen::Index component = 0; component < 5; ++component) {
      Vector5d delta = Vector5d::Zero();
      delta[component] = finite_difference_steps[component];
      const FeatureVector features_plus = normalizedObservationFeatures(
          rightUpdateFiveDof(result.transform_base_female, delta),
          observations_base_male, manifold);
      const FeatureVector features_minus = normalizedObservationFeatures(
          rightUpdateFiveDof(result.transform_base_female, -delta),
          observations_base_male, manifold);
      for (std::size_t index = 0U; index < observations_base_male.size();
           ++index) {
        // 同一外层迭代中冻结邻域、中心和法向，避免最近邻跳变污染数值雅可比。
        jacobian(static_cast<Eigen::Index>(index), component) =
            state.normals[index].dot(features_plus[index] -
                                     features_minus[index]) /
            (2.0 * finite_difference_steps[component]);
      }
    }

    bool accepted = false;
    Vector5d accepted_update = Vector5d::Zero();
    LocalNormalState accepted_state = state;
    double used_damping = damping;
    for (std::size_t trial = 0U; trial < options.max_lm_trials; ++trial) {
      std::size_t rank = 0U;
      double condition = std::numeric_limits<double>::infinity();
      Vector5d update = solveScaledDampedLeastSquares(
          jacobian, state.residuals, state.weights, parameter_scales,
          used_damping, options.svd_relative_cutoff, &rank, &condition);
      limitUpdate(&update, options.max_translation_step,
                  options.max_rotation_step);
      const Eigen::Matrix4d candidate_target =
          rightUpdateFiveDof(result.transform_base_female, update);
      LocalNormalState candidate_state = localNormalState(
          candidate_target, observations_base_male, manifold, options);
      result.scaled_jacobian_rank = rank;
      result.scaled_jacobian_condition = condition;
      if (countMask(candidate_state.inlier_mask) >=
              options.min_quality_observations &&
          std::isfinite(candidate_state.robust_loss) &&
          candidate_state.robust_loss < state.robust_loss) {
        accepted = true;
        accepted_update = update;
        accepted_state = std::move(candidate_state);
        result.transform_base_female = candidate_target;
        damping = std::max(used_damping * options.damping_decrease_factor,
                           std::numeric_limits<double>::epsilon());
        break;
      }
      used_damping *= options.damping_increase_factor;
    }
    if (!accepted) {
      break;
    }

    const double relative_improvement =
        (state.robust_loss - accepted_state.robust_loss) /
        std::max(std::abs(state.robust_loss), 1.0e-12);
    state = std::move(accepted_state);
    if (state.robust_loss < best_loss) {
      best_loss = state.robust_loss;
      best_target = result.transform_base_female;
    }
    if ((accepted_update.head<2>().norm() <= options.translation_tolerance &&
         accepted_update.tail<3>().norm() <= options.rotation_tolerance) ||
        relative_improvement <= options.relative_loss_tolerance) {
      break;
    }
  }

  result.transform_base_female = best_target;
  const LocalNormalState final_state = localNormalState(
      result.transform_base_female, observations_base_male, manifold, options);
  result.quality_observation_count = countMask(final_state.quality_mask);
  result.inlier_observation_count = countMask(final_state.inlier_mask);
  result.robust_loss_final = final_state.robust_loss;
  result.median_eigenvalue_ratio = median(final_state.eigenvalue_ratios);
  result.median_knn_distance = median(final_state.knn_distances);
  result.sufficient_quality =
      result.inlier_observation_count >= options.min_quality_observations &&
      std::isfinite(result.robust_loss_final);
  return result;
}

CorrectionResult
correctFemalePose(const TransformVector &observations_base_male,
                  const Eigen::Matrix4d &current_transform_base_female,
                  const ContactManifold &manifold,
                  const RegistrationOptions &registration_options,
                  const CorrectionOptions &correction_options) {
  validateCorrectionOptions(correction_options);
  return correctionFromRegistration(
      current_transform_base_female,
      estimateFemalePose(observations_base_male, current_transform_base_female,
                         manifold, registration_options),
      correction_options);
}

CorrectionResult correctFemalePoseLocalNormal(
    const TransformVector &observations_base_male,
    const Eigen::Matrix4d &current_transform_base_female,
    const ContactManifold &manifold,
    const LocalNormalRegistrationOptions &registration_options,
    const CorrectionOptions &correction_options) {
  validateCorrectionOptions(correction_options);
  return correctionFromRegistration(
      current_transform_base_female,
      estimateFemalePoseLocalNormal(observations_base_male,
                                    current_transform_base_female, manifold,
                                    registration_options),
      correction_options);
}

} // namespace space_assembly_estimation
