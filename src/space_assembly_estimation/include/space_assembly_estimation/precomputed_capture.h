#pragma once

#include <space_assembly_estimation/capture_anchor_transport.h>
#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>
#include <Eigen/Geometry>
#include <string>
#include <stdexcept>

namespace capture_research {
inline constexpr const char* kPrecomputedModel = "hardware_b07_add157_20000_unbalanced";

struct PrecomputedCapture {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Matrix4d prior = Eigen::Matrix4d::Identity();
  AnchorPayload anchor;
  AnchorBinding binding;
  std::string source_block, solver_version, source_digest;
  std::size_t observations = 0, iterations = 0;
  bool training_overlap = false;
};

template<int R, int C>
Eigen::Matrix<double,R,C> readCaptureMatrix(const boost::property_tree::ptree& tree) {
  if (tree.size() != R*C) throw std::invalid_argument("fixed capture matrix size mismatch");
  Eigen::Matrix<double,R,C> result;
  int i=0;
  for (const auto& value : tree) {
    if (!value.first.empty() || !value.second.empty())
      throw std::invalid_argument("fixed capture matrix must be a flat array");
    result(i/C,i%C)=value.second.get_value<double>(); ++i;
  }
  if (!result.allFinite()) throw std::invalid_argument("nonfinite fixed capture matrix");
  return result;
}

inline void checkCapturePose(const Eigen::Matrix4d& pose) {
  const Eigen::Matrix3d r=pose.topLeftCorner<3,3>();
  if (!pose.allFinite() ||
      (pose.row(3)-Eigen::RowVector4d(0,0,0,1)).cwiseAbs().maxCoeff()>1e-8 ||
      (r.transpose()*r-Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff()>1e-8 ||
      std::abs(r.determinant()-1)>1e-8)
    throw std::invalid_argument("invalid fixed capture SE3 pose");
}

// Loads only frozen targets and curvature. No manifold, observations or solver.
inline PrecomputedCapture loadPrecomputedCapture(
    const std::string& path, const std::string& block, const std::string& method,
    const std::string& bias, const std::string& base_frame,
    const Eigen::Matrix4d& expected_prior, const Eigen::Matrix4d& nominal_goal,
    const V5& mobility) {
  if ((method!="pcf_rac" && method!="cmr_rac") || path.empty() || path.front()!='/')
    throw std::invalid_argument("fixed capture requires an absolute file and PCF/CMR RAC role");
  boost::property_tree::ptree root;
  boost::property_tree::read_json(path,root);
  if (root.get<std::string>("schema")!="precomputed_capture_v1" ||
      root.get<std::string>("model_id")!=kPrecomputedModel ||
      root.get<int>("offline_positions")!=20000 ||
      root.get<std::string>("information_coordinates")!="target_local_right_x_y_z_rx_ry_rz" ||
      root.get<std::string>("information_units")!="standardized_height_squared_per_m_rad_outer_product")
    throw std::invalid_argument("fixed capture model/coordinate/units mismatch");
  const auto& b=root.get_child("records."+block);
  if (b.get<std::string>("source_block")!=block || b.get<std::string>("bias_id")!=bias ||
      b.get<std::string>("base_frame")!=base_frame)
    throw std::invalid_argument("fixed capture source/bias/frame mismatch");
  PrecomputedCapture out;
  out.source_block=block;
  out.source_digest=b.get<std::string>("source_content_digest");
  out.observations=b.get<std::size_t>("observations");
  out.training_overlap=b.get<bool>("training_overlap");
  if (out.observations<100 || out.observations>10000)
    throw std::invalid_argument("fixed capture observation count mismatch");
  out.prior=readCaptureMatrix<4,4>(b.get_child("prior_row_major"));
  checkCapturePose(out.prior); checkCapturePose(expected_prior);
  if ((out.prior-expected_prior).cwiseAbs().maxCoeff()>1e-12)
    throw std::invalid_argument("fixed capture prior differs from current taught/bias frame");
  const auto& m=b.get_child("methods."+method);
  out.anchor.applied_target=readCaptureMatrix<4,4>(m.get_child("target_row_major"));
  out.anchor.information_target=readCaptureMatrix<4,4>(m.get_child("information_target_row_major"));
  checkCapturePose(out.anchor.applied_target);
  if ((out.anchor.applied_target-out.anchor.information_target).cwiseAbs().maxCoeff()!=0.)
    throw std::invalid_argument("fixed RAC information does not match adopted target");
  out.anchor.information_target6=readCaptureMatrix<6,6>(m.get_child("information_target6_row_major"));
  out.anchor.information_source="applied_target";
  out.anchor.anchor_id="precomputed/"+block+"/"+method;
  out.anchor.processing_seconds=0.;  // No information computation during this capture.
  out.anchor.diagnostics_json="{\"source\":\"precomputed\",\"information_recomputed\":false}";
  out.solver_version=m.get<std::string>("solver_version");
  out.iterations=m.get<std::size_t>("iterations");
  const std::string expected_solver=method=="pcf_rac" ? "pcf_se3_single60_v1" : "symmetric_cmr_nearest_group6_single60_v1";
  if (out.solver_version!=expected_solver || out.iterations<1 || out.iterations>(method=="pcf_rac" ? 20U : 100U))
    throw std::invalid_argument("fixed capture solver identity mismatch");
  out.binding=bindCaptureAnchor(out.anchor.information_target6,nominal_goal,mobility);
  return out;
}
}  // namespace capture_research
