#pragma once

#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <space_assembly_estimation/contact_field_model.h>

namespace space_assembly_estimation {
namespace contact_field {

inline constexpr const char *kPcfSolverVersion = "pcf_se3_single60_v1";
inline constexpr std::size_t kMinObservations = 100U;
inline constexpr std::size_t kMaxObservations = 10000U;
inline constexpr int kPcfIterations = 20;

// Observation gate of every registration system: 100--10000 poses, at least
// 100 distinct, and the interface's minimum coverage (m, rad) relative to the
// first pose. The samples are not changed.
struct ObservationGate {
  std::size_t distinct = 0U;
  double translation_coverage = 0.0;  // max |Log(T_0^-1 T_i)| translation part, m
  double rotation_coverage = 0.0;     // max rotation part, rad
};
ObservationGate validateObservations(const TransformVector &observations_base_male, double minimum_translation,
                                     double minimum_rotation);

struct PcfIteration {
  int iteration = 0;
  double loss = 0.0;
  bool accepted = false;
  int rank = 0;
  double condition = 0.0;  // +inf when fewer than two observable directions
  std::size_t used = 0U;
  double mean_neighborhood_radius = 0.0;
};

struct PcfResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Matrix4d estimate_base_target = Eigen::Matrix4d::Identity();
  std::vector<PcfIteration> history;
};

// Pose-only PCF registration with the frozen K60 field: every observation is
// kept, the update is a right SE(3) increment, one supplied initial guess.
PcfResult estimatePcf(const ContactFieldModel &model, const TransformVector &observations_base_male,
                      const Eigen::Matrix4d &prior_base_target);

// PCF from several starts, the first being the prior: the prior-start estimate is
// kept unless another start reaches at most kPcfReplacementRatio of its final loss,
// in which case the start with the lowest loss is taken.
inline constexpr const char *kPcfStartsSolverVersion = "pcf_se3_single60_starts8_halving_v1";
inline constexpr double kPcfReplacementRatio = 0.5;

struct PcfStartsResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Matrix4d estimate_base_target = Eigen::Matrix4d::Identity();
  std::vector<PcfResult, Eigen::aligned_allocator<PcfResult>> starts;
  std::vector<double> losses;
  std::size_t chosen = 0U;
};
PcfStartsResult estimatePcfStarts(const ContactFieldModel &model, const TransformVector &observations_base_male,
                                  const TransformVector &starts_base_target);

// Gauss-Newton information of the frozen single60 residual at a target,
// in target-local right twist coordinates [x y z rx ry rz]; not a covariance.
struct Information {
  Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero();
  Eigen::Matrix<double, Eigen::Dynamic, 6, Eigen::RowMajor> jacobian;
  Eigen::VectorXd residual;
  Eigen::VectorXd weights;
  Eigen::Matrix<double, 6, 1> scaled_singular_values = Eigen::Matrix<double, 6, 1>::Zero();
  int scaled_rank = 0;
  // Support statistics of the frozen K60 queries.
  std::size_t observations = 0U;
  std::size_t local_valid_count = 0U;
  std::size_t eligible_min = 0U;
  double eligible_median = 0.0;
  double radius_max = 0.0;
  double radius_median = 0.0;
  double fraction_radius_above_1_5 = 0.0;
  double weight_effective_count = 0.0;
  double residual_rms = 0.0;
};
Information extractInformation(const ContactFieldModel &model, const TransformVector &observations_base_male,
                               const Eigen::Matrix4d &target_base_female);

// Information-matrix scale used for PSD checks: 1 mm and 1 degree.
Eigen::Matrix<double, 6, 1> informationParameterScale();

} // namespace contact_field
} // namespace space_assembly_estimation
