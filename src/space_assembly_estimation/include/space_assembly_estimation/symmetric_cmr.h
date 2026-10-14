#pragma once

#include <cstddef>
#include <vector>

#include <Eigen/Core>

#include <space_assembly_estimation/contact_field_model.h>

namespace space_assembly_estimation {
namespace contact_field {

inline constexpr const char *kCmrSolverVersion = "symmetric_cmr_nearest_group6_single60_v1";
inline constexpr int kCmrIterations = 100;

struct CmrIteration {
  int iteration = 0;
  double step_translation = 0.0;
  double step_rotation = 0.0;
};

struct CmrResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Matrix4d estimate_base_target = Eigen::Matrix4d::Identity();
  std::vector<CmrIteration> history;
};

// Nearest-pose K60 symmetric contact-manifold registration (CMR baseline):
// six DoF, one supplied prior, offline PCA normals at stored points, online
// PCA normals from all observations and chart-consistent group-mean updates.
class SymmetricCmr {
public:
  explicit SymmetricCmr(const ContactFieldModel &model);

  CmrResult solve(const TransformVector &observations_base_male,
                  const Eigen::Matrix4d &prior_base_target) const;

private:
  const ContactFieldModel &model_;
  std::vector<double> offline_normals_;  // N x 6
};

// SE(3) exponential/logarithm of the CMR reproduction ([v, w] order).
Eigen::Matrix4d cmrExp(const Vector6d &tangent);
Vector6d cmrLog(const Eigen::Matrix4d &transform);

} // namespace contact_field
} // namespace space_assembly_estimation
