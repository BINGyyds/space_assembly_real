#include "space_assembly_estimation/registration.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <unordered_set>

namespace space_assembly_estimation {
namespace {

namespace lie = space_assembly_common::lie_group;

constexpr double kCoordinateResolution = 1.0e-9;

using CoordinateKey = std::array<std::int64_t, lie::kTaskDof>;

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

CorrectionResult
correctFemalePose(const TransformVector &observations_base_male,
                  const Eigen::Matrix4d &current_transform_base_female,
                  const ContactManifold &manifold,
                  const RegistrationOptions &registration_options,
                  const CorrectionOptions &correction_options) {
  if (!std::isfinite(correction_options.alpha) ||
      correction_options.alpha <= 0.0 || correction_options.alpha > 1.0 ||
      !std::isfinite(correction_options.max_translation) ||
      correction_options.max_translation < 0.0 ||
      !std::isfinite(correction_options.max_rotation) ||
      correction_options.max_rotation < 0.0) {
    throw std::runtime_error("contact manifold correction options are invalid");
  }

  CorrectionResult result;
  result.registration =
      estimateFemalePose(observations_base_male, current_transform_base_female,
                         manifold, registration_options);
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

} // namespace space_assembly_estimation
