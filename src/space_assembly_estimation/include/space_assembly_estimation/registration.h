#pragma once

#include <cstddef>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <space_assembly_common/geometry.h>

#include "space_assembly_estimation/contact_manifold.h"

namespace space_assembly_estimation {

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

struct LocalNormalRegistrationOptions {
  std::size_t knn_neighbors = 20U;
  double trim_fraction = 0.10;
  double huber_delta = 0.10;
  double damping = 0.005;
  std::size_t iterations = 20U;
  double translation_fd_step = 1.0e-5;
  double rotation_fd_step = 1.0e-4;
  double max_translation_step = 0.003;
  double max_rotation_step = 0.017453292519943295;
  double translation_parameter_scale = 0.002;
  double rotation_parameter_scale = 0.017453292519943295;
  double max_eigenvalue_ratio = 0.50;
  double max_knn_distance = 1.50;
  std::size_t min_quality_observations = 20U;
  std::size_t max_lm_trials = 6U;
  double damping_increase_factor = 10.0;
  double damping_decrease_factor = 0.3;
  double svd_relative_cutoff = 1.0e-6;
  double relative_loss_tolerance = 1.0e-5;
  double translation_tolerance = 1.0e-6;
  double rotation_tolerance = 0.00017453292519943296;
};

// 单初值Symmetric CMR基线：在线侧和参考侧都由局部PCA估计法向，
// 两侧点到面投影取平均后直接生成六自由度右乘更新。为保证公平比较，
// 它与RN-CMR共用特征尺度、KNN邻域、步长限幅和收敛阈值，但不使用
// RN-CMR新增的质量门控、trim、Huber、LM接受规则或SVD方向截断。
RegistrationResult estimateFemalePoseSymmetricCmr(
    const TransformVector &observations_base_male,
    const Eigen::Matrix4d &initial_transform_base_female,
    const ContactManifold &manifold,
    const LocalNormalRegistrationOptions &options =
        LocalNormalRegistrationOptions{});

RegistrationResult estimateFemalePoseLocalNormal(
    const TransformVector &observations_base_male,
    const Eigen::Matrix4d &initial_transform_base_female,
    const ContactManifold &manifold,
    const LocalNormalRegistrationOptions &options =
        LocalNormalRegistrationOptions{});

struct CorrectionOptions {
  // 对右误差 Log(prior^-1 estimate) 的三维平移向量作范数限幅，保留 z。
  double alpha = 1.0;
  double max_translation = 0.012;
  // Per-component bound on the right-error rotation vector, in radians.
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

// Shared six-DOF right-error translation-norm/rotation-component limiter.
CorrectionResult applyRegistrationCorrection(
    const Eigen::Matrix4d &current_transform_base_female,
    const RegistrationResult &registration,
    const CorrectionOptions &correction_options);

CorrectionResult correctFemalePoseSymmetricCmr(
    const TransformVector &observations_base_male,
    const Eigen::Matrix4d &current_transform_base_female,
    const ContactManifold &manifold,
    const LocalNormalRegistrationOptions &registration_options,
    const CorrectionOptions &correction_options);

CorrectionResult correctFemalePoseLocalNormal(
    const TransformVector &observations_base_male,
    const Eigen::Matrix4d &current_transform_base_female,
    const ContactManifold &manifold,
    const LocalNormalRegistrationOptions &registration_options,
    const CorrectionOptions &correction_options);

} // namespace space_assembly_estimation
