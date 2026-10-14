#include "space_assembly_estimation/registration.h"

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

void validateCorrectionOptions(const CorrectionOptions &options) {
  if (!std::isfinite(options.alpha) || options.alpha <= 0.0 ||
      options.alpha > 1.0) {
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
  // Do not truncate the estimated target; RAC has independent capture bounds.
  result.applied_delta = correction_options.alpha * result.raw_delta;
  if (correction_options.alpha == 1.0) {
    // Preserve the frozen target exactly; avoid an unnecessary Log/Exp round trip.
    result.corrected_transform_base_female = result.estimated_transform_base_female;
  } else {
    result.corrected_transform_base_female =
        current_transform_base_female * lie::expTransform(result.applied_delta);
  }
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

} // namespace space_assembly_estimation
