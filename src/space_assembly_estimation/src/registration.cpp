#include "space_assembly_estimation/registration.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace space_assembly_estimation {
namespace {

namespace lie = space_assembly_common::lie_group;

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
