#include "space_assembly_estimation/registration.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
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

void validateSymmetricCmrOptions(const LocalNormalRegistrationOptions &options,
                                 std::size_t manifold_size) {
  const bool invalid_positive = options.iterations == 0U ||
                                !std::isfinite(options.max_translation_step) ||
                                options.max_translation_step <= 0.0 ||
                                !std::isfinite(options.max_rotation_step) ||
                                options.max_rotation_step <= 0.0 ||
                                !std::isfinite(options.translation_tolerance) ||
                                options.translation_tolerance <= 0.0 ||
                                !std::isfinite(options.rotation_tolerance) ||
                                options.rotation_tolerance <= 0.0;
  if (invalid_positive || options.knn_neighbors < 3U ||
      options.knn_neighbors > manifold_size) {
    throw std::runtime_error("symmetric CMR options are invalid");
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

std::vector<std::size_t> nearestFeatureIndices(const FeatureVector &features,
                                               const lie::Vector6d &query,
                                               std::size_t requested_count) {
  if (requested_count == 0U || requested_count > features.size()) {
    throw std::runtime_error("online KNN count is invalid");
  }
  std::vector<std::pair<double, std::size_t>> distances;
  distances.reserve(features.size());
  for (std::size_t index = 0U; index < features.size(); ++index) {
    distances.emplace_back((query - features[index]).squaredNorm(), index);
  }
  if (requested_count < distances.size()) {
    std::nth_element(distances.begin(),
                     distances.begin() +
                         static_cast<std::ptrdiff_t>(requested_count),
                     distances.end());
    distances.resize(requested_count);
  }
  std::sort(distances.begin(), distances.end());
  std::vector<std::size_t> indices;
  indices.reserve(requested_count);
  for (const auto &distance : distances) {
    indices.push_back(distance.second);
  }
  return indices;
}

template <typename FeatureAccessor>
lie::Vector6d principalNormal(std::size_t count, const FeatureAccessor &feature,
                              lie::Vector6d *center) {
  *center = lie::Vector6d::Zero();
  for (std::size_t index = 0U; index < count; ++index) {
    *center += feature(index);
  }
  *center /= static_cast<double>(count);

  Eigen::Matrix<double, lie::kTaskDof, lie::kTaskDof> covariance =
      Eigen::Matrix<double, lie::kTaskDof, lie::kTaskDof>::Zero();
  for (std::size_t index = 0U; index < count; ++index) {
    const lie::Vector6d centered = feature(index) - *center;
    covariance.noalias() += centered * centered.transpose();
  }
  covariance /= static_cast<double>(count - 1U);
  const Eigen::SelfAdjointEigenSolver<decltype(covariance)> solver(covariance);
  if (solver.info() != Eigen::Success) {
    throw std::runtime_error("symmetric CMR local PCA failed");
  }
  return solver.eigenvectors().col(0);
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
  // Retain all six estimated target coordinates. Axial force control remains
  // separate from the five-coordinate RAC correction during capture.
  limitNorm(limited_delta.head<3>(), correction_options.max_translation);
  // Execution bound on each component of Log(prior^-1 estimate), matching simulation.
  limited_delta.tail<3>() = limited_delta.tail<3>().cwiseMax(-correction_options.max_rotation)
      .cwiseMin(correction_options.max_rotation);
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

RegistrationResult estimateFemalePoseSymmetricCmr(
    const TransformVector &observations_base_male,
    const Eigen::Matrix4d &initial_transform_base_female,
    const ContactManifold &manifold,
    const LocalNormalRegistrationOptions &options) {
  if (observations_base_male.empty()) {
    throw std::runtime_error("registration requires at least one observation");
  }
  validateSymmetricCmrOptions(options, manifold.size());
  const std::size_t neighbors =
      std::min(options.knn_neighbors, observations_base_male.size());
  if (neighbors < 3U) {
    throw std::runtime_error(
        "symmetric CMR requires at least three observations");
  }

  RegistrationResult result;
  result.backend = "symmetric_cmr_single_start";
  result.transform_base_female = initial_transform_base_female;
  result.quality_observation_count = observations_base_male.size();
  result.inlier_observation_count = observations_base_male.size();

  for (std::size_t iteration = 0U; iteration < options.iterations;
       ++iteration) {
    const FeatureVector features = normalizedObservationFeatures(
        result.transform_base_female, observations_base_male, manifold);
    lie::Vector6d mean_symmetric_projection = lie::Vector6d::Zero();
    double squared_projection_sum = 0.0;

    for (std::size_t observation_index = 0U;
         observation_index < features.size(); ++observation_index) {
      const auto reference_neighbors =
          manifold.nearestNeighbors(features[observation_index], neighbors);
      lie::Vector6d reference_center;
      const lie::Vector6d reference_normal = principalNormal(
          reference_neighbors.size(),
          [&manifold, &reference_neighbors](std::size_t index) {
            return manifold.normalizedFeature(reference_neighbors[index].index);
          },
          &reference_center);

      // 对称CMR还要由当前在线子流形估计一条法向；这正是它与RN-CMR
      // 仅使用参考流形法向之间的核心算法差异。
      const std::vector<std::size_t> online_neighbors = nearestFeatureIndices(
          features, features[observation_index], neighbors);
      lie::Vector6d online_center;
      const lie::Vector6d online_normal = principalNormal(
          online_neighbors.size(),
          [&features, &online_neighbors](std::size_t index) {
            return features[online_neighbors[index]];
          },
          &online_center);
      (void)online_center;

      const lie::Vector6d displacement =
          features[observation_index] - reference_center;
      const lie::Vector6d reference_projection =
          displacement.dot(reference_normal) * reference_normal;
      const lie::Vector6d online_projection =
          displacement.dot(online_normal) * online_normal;
      const lie::Vector6d symmetric_projection =
          0.5 * (reference_projection + online_projection);
      mean_symmetric_projection += symmetric_projection;
      squared_projection_sum += symmetric_projection.squaredNorm();
    }

    mean_symmetric_projection /= static_cast<double>(features.size());
    result.mean_projection_distance =
        0.5 * squared_projection_sum / static_cast<double>(features.size());

    lie::Vector6d update =
        mean_symmetric_projection.cwiseProduct(manifold.featureScale());
    limitNorm(update.head<3>(), options.max_translation_step);
    limitNorm(update.tail<3>(), options.max_rotation_step);
    result.transform_base_female *= lie::expTransform(update);
    result.registration_dof = 6U;
    result.initial_guesses = 1U;
    result.solver_version = "symmetric_cmr_se3_single_v1";
    result.iterations = iteration + 1U;
    if (update.head<3>().norm() <= options.translation_tolerance &&
        update.tail<3>().norm() <= options.rotation_tolerance) {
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

CorrectionResult applyRegistrationCorrection(
    const Eigen::Matrix4d &current_transform_base_female,
    const RegistrationResult &registration,
    const CorrectionOptions &correction_options) {
  validateCorrectionOptions(correction_options);
  const auto require_se3 = [](const Eigen::Matrix4d &pose) {
    const Eigen::Matrix3d rotation = pose.block<3, 3>(0, 0);
    if (!pose.allFinite() ||
        (pose.row(3) - Eigen::RowVector4d(0, 0, 0, 1)).cwiseAbs().maxCoeff() > 1e-8 ||
        (rotation.transpose()*rotation - Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() > 1e-8 ||
        std::abs(rotation.determinant() - 1.0) > 1e-8) {
      throw std::runtime_error("external correction pose is not finite SE(3)");
    }
  };
  require_se3(current_transform_base_female);
  require_se3(registration.transform_base_female);
  const CorrectionResult result = correctionFromRegistration(
      current_transform_base_female, registration, correction_options);
  if (!result.raw_delta.allFinite() || !result.applied_delta.allFinite() ||
      !std::isfinite(result.raw_delta.norm()) || !std::isfinite(result.applied_delta.norm())) {
    throw std::runtime_error("external correction overflowed its SE3 log or norm limits");
  }
  require_se3(result.corrected_transform_base_female);
  return result;
}

CorrectionResult correctFemalePoseSymmetricCmr(
    const TransformVector &observations_base_male,
    const Eigen::Matrix4d &current_transform_base_female,
    const ContactManifold &manifold,
    const LocalNormalRegistrationOptions &registration_options,
    const CorrectionOptions &correction_options) {
  validateCorrectionOptions(correction_options);
  return correctionFromRegistration(
      current_transform_base_female,
      estimateFemalePoseSymmetricCmr(observations_base_male,
                                     current_transform_base_female, manifold,
                                     registration_options),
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
