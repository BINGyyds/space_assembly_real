#pragma once

#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <space_assembly_common/geometry.h>

namespace space_assembly_estimation {

// Registration itself runs in the frozen contact-field worker
// (scripts/contact_field_worker.py); this module holds the observation filter
// and the C++ side of applying its result.
inline constexpr const char* kPcfSolverVersion = "pcf_se3_single60_v1";

using TransformVector =
    std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>;

TransformVector deduplicateObservations(const TransformVector &observations);

// 按相邻“已接收样本”的位姿变化去重；任一平移或姿态阈值达到即保留。
TransformVector
filterObservationsByPoseChange(const TransformVector &observations,
                               double minimum_translation,
                               double minimum_rotation);

struct RegistrationResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d transform_base_female = Eigen::Matrix4d::Identity();
  std::size_t iterations = 0U;
  double mean_projection_distance = 0.0;
  std::string backend;
  std::string solver_version;
  std::size_t registration_dof = 0U;
  std::size_t initial_guesses = 0U;
  std::size_t quality_observation_count = 0U;
  std::size_t inlier_observation_count = 0U;
  double robust_loss_initial = std::numeric_limits<double>::quiet_NaN();
  double robust_loss_final = std::numeric_limits<double>::quiet_NaN();
  double median_eigenvalue_ratio = std::numeric_limits<double>::quiet_NaN();
  double median_knn_distance = std::numeric_limits<double>::quiet_NaN();
  std::size_t scaled_jacobian_rank = 0U;
  double scaled_jacobian_condition = std::numeric_limits<double>::infinity();
  bool sufficient_quality = true;
};

struct CorrectionOptions {
  // Apply the full six-DoF estimate at alpha=1; capture bounds are separate.
  double alpha = 1.0;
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

// Apply the six-DOF right-error update scaled by alpha; no execution clipping.
CorrectionResult applyRegistrationCorrection(
    const Eigen::Matrix4d &current_transform_base_female,
    const RegistrationResult &registration,
    const CorrectionOptions &correction_options);

} // namespace space_assembly_estimation
