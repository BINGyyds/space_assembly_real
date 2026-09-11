#include <space_assembly_estimation/capture_anchor_binding.h>

#include <Eigen/Eigenvalues>
#include <Eigen/LU>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

namespace capture_research {
namespace {

Eigen::Matrix3d skew(const Eigen::Vector3d& p) {
  Eigen::Matrix3d result;
  result << 0., -p.z(), p.y(), p.z(), 0., -p.x(), -p.y(), p.x(), 0.;
  return result;
}

template <int N>
Eigen::Matrix<double, N, N> checkedSymmetricPSD(
    const Eigen::Matrix<double, N, N>& input, const char* name,
    double relative_psd_tolerance) {
  if (!input.allFinite())
    throw std::invalid_argument(std::string(name) + " must be finite");
  // Scaling before subtraction/eigensolving avoids an otherwise accidental
  // overflow during validation of finite but extreme service values.
  const double scale = std::max(1., input.cwiseAbs().maxCoeff());
  const Eigen::Matrix<double, N, N> scaled = input / scale;
  if ((scaled - scaled.transpose()).norm() > 1e-10 * std::max(1., scaled.norm()))
    throw std::invalid_argument(std::string(name) + " must be symmetric");
  const Eigen::Matrix<double, N, N> symmetric_scaled =
      0.5 * scaled + 0.5 * scaled.transpose();
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double, N, N>> eigen(
      symmetric_scaled, Eigen::EigenvaluesOnly);
  if (eigen.info() != Eigen::Success || !eigen.eigenvalues().allFinite() ||
      eigen.eigenvalues().minCoeff() <
          -relative_psd_tolerance * std::max(1., symmetric_scaled.norm()))
    throw std::invalid_argument(std::string(name) + " must be PSD");
  // Tolerate roundoff asymmetry; do not clip eigenvalues, change rank or insert
  // a registration damping/prior term into the supplied curvature.
  return 0.5 * input + 0.5 * input.transpose();
}

}  // namespace

AnchorBinding bindCaptureAnchor(const M6& information_target6,
                               const Eigen::Matrix4d& nominal_goal_F_reference,
                               const V5& mobility,
                               double time_constant_s) {
  if (!mobility.allFinite() || (mobility.array() <= 0.).any() ||
      !std::isfinite(time_constant_s) || time_constant_s <= 0.)
    throw std::invalid_argument("positive finite mobility and time constant required");
  if (!nominal_goal_F_reference.allFinite() ||
      (nominal_goal_F_reference.row(3) - Eigen::RowVector4d(0., 0., 0., 1.)).norm() > 1e-10)
    throw std::invalid_argument("nominal goal must be a finite homogeneous pose");
  const Eigen::Matrix3d rotation = nominal_goal_F_reference.topLeftCorner<3, 3>();
  const Eigen::Matrix3d rotation_product = rotation.transpose() * rotation;
  if (!rotation_product.allFinite() ||
      (rotation_product - Eigen::Matrix3d::Identity()).norm() > 1e-8 ||
      !std::isfinite(rotation.determinant()) ||
      std::abs(rotation.determinant() - 1.) > 1e-8)
    throw std::invalid_argument("nominal goal requires a proper SO(3) rotation");
  const M6 input = checkedSymmetricPSD<6>(information_target6, "information_target6", 1e-10);

  AnchorBinding result;
  result.time_constant_s = time_constant_s;
  result.capture_body_jacobian6x5.topLeftCorner<3, 2>() = rotation.transpose().leftCols<2>();
  result.capture_body_jacobian6x5.bottomRightCorner<3, 3>().setIdentity();
  M6 adjoint = M6::Zero();
  adjoint.topLeftCorner<3, 3>() = rotation;
  adjoint.bottomRightCorner<3, 3>() = rotation;
  adjoint.topRightCorner<3, 3>() =
      skew(nominal_goal_F_reference.topRightCorner<3, 1>()) * rotation;
  result.target_from_capture_jacobian6x5 = -adjoint * result.capture_body_jacobian6x5;
  if (!adjoint.allFinite() || !result.target_from_capture_jacobian6x5.allFinite())
    throw std::invalid_argument("nominal goal pullback overflow");
  const M5 raw_information = result.target_from_capture_jacobian6x5.transpose() *
      input * result.target_from_capture_jacobian6x5;
  result.information_q5 = checkedSymmetricPSD<5>(raw_information, "information_q5", 1e-8);
  const V5 root_mobility = mobility.array().sqrt();
  const M5 raw_normalized = root_mobility.asDiagonal() * result.information_q5 * root_mobility.asDiagonal();
  result.normalized_information = checkedSymmetricPSD<5>(raw_normalized, "normalized_information", 1e-8);
  result.information_trace = result.normalized_information.trace();
  if (!std::isfinite(result.information_trace) || result.information_trace <= 1e-20)
    throw std::invalid_argument("uninformative or nonfinite projected information trace");
  result.normalized_shape = 0.2 * M5::Identity() +
      0.8 * (result.normalized_information / (result.information_trace / 5.));
  const V5 inverse_root = root_mobility.cwiseInverse();
  const M5 raw_stiffness = inverse_root.asDiagonal() * result.normalized_shape * inverse_root.asDiagonal() / time_constant_s;
  result.stiffness = checkedSymmetricPSD<5>(raw_stiffness, "stiffness", 1e-10);
  if (!result.normalized_shape.allFinite() || !inverse_root.allFinite())
    throw std::invalid_argument("derived anchor overflow");
  return result;
}
}  // namespace capture_research
