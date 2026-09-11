#pragma once

// Pure Eigen geometry/math binding. No ROS, controller state, file IO, truth,
// covariance inversion, or data collection is performed here.
#include <Eigen/Core>
#include <space_assembly_estimation/research_anchored_step.h>

namespace capture_research {
using M6 = Eigen::Matrix<double, 6, 6>;
using M65 = Eigen::Matrix<double, 6, 5>;

struct AnchorBinding {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  M65 capture_body_jacobian6x5 = M65::Zero();
  M65 target_from_capture_jacobian6x5 = M65::Zero();
  M5 information_q5 = M5::Zero();
  M5 normalized_information = M5::Zero();
  M5 normalized_shape = M5::Zero();
  M5 stiffness = M5::Zero();
  double information_trace = 0.;
  double time_constant_s = 5.;
};

// information_target6: SI Gauss--Newton residual curvature, for a target-local
// RIGHT SE(3) perturbation [dx,dy,dz,rx,ry,rz] in m/rad. It is NOT covariance.
// nominal_goal_F_reference: fixed nominal reference pose in the estimated
// target/female frame, including its original translation/rotation offset.
// mobility: q=[target xy (m), Log(R_c) (rad)] mobility, strictly positive.
//
// Frozen v2: phi=0, B=diag(R_goal^T E_xy,I3), A=-Ad(T_goal) B;
// Iq=A^T I6 A; G=sqrt(D) Iq sqrt(D);
// shape=.2 I+.8 G/(tr(G)/5); Lambda=D^-1/2 shape D^-1/2 / tau.
// Bind ONCE at the applied registration anchor before capture. Do not call on
// each measured/reference pose, which would create an unaccounted moving metric.
// The caller must validate the service response's coordinate/unit/provenance
// metadata; numerical PSD checks cannot identify a mislabeled covariance.
// Throws std::invalid_argument for invalid inputs or nonfinite derived values.
AnchorBinding bindCaptureAnchor(const M6& information_target6,
                               const Eigen::Matrix4d& nominal_goal_F_reference,
                               const V5& mobility,
                               double time_constant_s = 5.0);
}  // namespace capture_research
