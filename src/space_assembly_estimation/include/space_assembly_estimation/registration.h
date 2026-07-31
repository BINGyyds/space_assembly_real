#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Core>

#include <space_assembly_common/geometry.h>

#include "space_assembly_estimation/contact_manifold.h"

namespace space_assembly_estimation {

using TransformVector =
    std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>;

TransformVector deduplicateObservations(const TransformVector &observations);

TransformVector selectTemporalObservations(const TransformVector &observations,
                                           std::size_t requested_count);

TransformVector selectCoverageObservations(const TransformVector &observations,
                                           std::size_t requested_count,
                                           double translation_scale,
                                           double rotation_scale);

struct RegistrationOptions {
  std::size_t iterations = 50U;
  double translation_tolerance = 1.0e-7;
  double rotation_tolerance = 1.7453292519943296e-5;
};

struct RegistrationResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d transform_base_female = Eigen::Matrix4d::Identity();
  std::size_t iterations = 0U;
  double mean_projection_distance = 0.0;
};

RegistrationResult
estimateFemalePose(const TransformVector &observations_base_male,
                   const Eigen::Matrix4d &initial_transform_base_female,
                   const ContactManifold &manifold,
                   const RegistrationOptions &options = RegistrationOptions{});

struct CorrectionOptions {
  // 平移限幅作用于 xy；z 方向估计只保留在 raw_delta 中，不下发修正。
  double alpha = 1.0;
  double max_translation = 0.012;
  double max_rotation = 0.03490658503988659;
};

struct CorrectionResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d corrected_transform_base_female = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d estimated_transform_base_female = Eigen::Matrix4d::Identity();
  space_assembly_common::lie_group::Vector6d raw_delta =
      space_assembly_common::lie_group::Vector6d::Zero();
  space_assembly_common::lie_group::Vector6d applied_delta =
      space_assembly_common::lie_group::Vector6d::Zero();
  RegistrationResult registration;
};

CorrectionResult
correctFemalePose(const TransformVector &observations_base_male,
                  const Eigen::Matrix4d &current_transform_base_female,
                  const ContactManifold &manifold,
                  const RegistrationOptions &registration_options,
                  const CorrectionOptions &correction_options);

} // namespace space_assembly_estimation
