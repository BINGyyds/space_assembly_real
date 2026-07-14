#pragma once

#include <cstdint>

#include <Eigen/Core>

#include <space_assembly_common/geometry.h>

namespace space_assembly_control {

namespace math {

using Vector6d = space_assembly_common::lie_group::Vector6d;
using Matrix6d = space_assembly_common::lie_group::Matrix6d;
using Matrix6x7d = Eigen::Matrix<double, 6, 7>;

} // namespace math

enum class ControllerType : std::uint8_t {
  kClassicalImpedance = 0,
  kSe3Impedance = 1,
};

enum class ComplianceFrame : std::uint8_t {
  kBase = 0,
  kTool = 1,
};

} // namespace space_assembly_control

#include <algorithm>
#include <cmath>

#include <Eigen/Cholesky>
#include <Eigen/Core>

namespace space_assembly_control {
namespace fixed_size_solver_checks {

constexpr double kMinimumPivotRatio = 1.0e-10;
constexpr double kResidualTolerance = 1.0e-8;

template <typename MatrixType, typename RhsType>
bool solvePositiveDefinite(const MatrixType &matrix, const RhsType &rhs,
                           RhsType *solution) noexcept {
  static_assert(MatrixType::RowsAtCompileTime != Eigen::Dynamic,
                "fixed-size matrix required");
  static_assert(MatrixType::ColsAtCompileTime ==
                    MatrixType::RowsAtCompileTime,
                "square matrix required");
  static_assert(static_cast<int>(RhsType::RowsAtCompileTime) ==
                    static_cast<int>(MatrixType::RowsAtCompileTime),
                "right-hand side row count must match matrix");
  static_assert(RhsType::RowsAtCompileTime != Eigen::Dynamic &&
                    RhsType::ColsAtCompileTime != Eigen::Dynamic,
                "fixed-size right-hand side required");
  if (solution == nullptr || !matrix.allFinite() || !rhs.allFinite()) {
    return false;
  }

  Eigen::LDLT<MatrixType, Eigen::Lower> decomposition;
  decomposition.compute(matrix);
  if (decomposition.info() != Eigen::Success) {
    return false;
  }
  const auto diagonal = decomposition.vectorD();
  if (!diagonal.allFinite() || diagonal.minCoeff() <= 0.0) {
    return false;
  }
  const double minimum_pivot = diagonal.cwiseAbs().minCoeff();
  const double maximum_pivot = diagonal.cwiseAbs().maxCoeff();
  if (!std::isfinite(minimum_pivot) || !std::isfinite(maximum_pivot) ||
      maximum_pivot <= 0.0 ||
      minimum_pivot / maximum_pivot < kMinimumPivotRatio) {
    return false;
  }

  *solution = decomposition.solve(rhs);
  if (decomposition.info() != Eigen::Success || !solution->allFinite()) {
    return false;
  }
  const RhsType residual = matrix * (*solution) - rhs;
  const double rhs_norm = rhs.norm();
  const double residual_norm = residual.norm();
  return residual.allFinite() && std::isfinite(rhs_norm) &&
         std::isfinite(residual_norm) &&
         residual_norm <=
             kResidualTolerance * std::max(1.0, rhs_norm);
}

} // namespace fixed_size_solver_checks
} // namespace space_assembly_control

#include <Eigen/Core>

#include "space_assembly_control/franka_model.h"

namespace space_assembly_control {

struct ImpedanceInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::ModelData model;
  Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
  math::Vector6d desired_body_twist = math::Vector6d::Zero();
  math::Vector6d desired_body_acceleration = math::Vector6d::Zero();
  math::Matrix6d native_stiffness = math::Matrix6d::Identity();
  math::Matrix6d native_damping = math::Matrix6d::Identity();
  math::Vector6d native_feedforward_wrench = math::Vector6d::Zero();
  math::Vector7d q_nominal = math::Vector7d::Zero();
  double dt = 0.001;
};

struct ImpedanceOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d torque = math::Vector7d::Zero();
  math::Vector6d error = math::Vector6d::Zero();
  math::Vector6d error_dot = math::Vector6d::Zero();
  math::Vector7d task_torque = math::Vector7d::Zero();
  math::Vector7d nullspace_torque = math::Vector7d::Zero();
  math::Vector6d jacobian_dot_q_dot = math::Vector6d::Zero();
};

class ImpedanceAlgorithm {
public:
  virtual ~ImpedanceAlgorithm() = default;
  virtual ControllerType type() const noexcept = 0;
  virtual void reset() noexcept = 0;
  virtual bool update(const ImpedanceInput &input,
                      ImpedanceOutput *output) noexcept = 0;
};

struct NullspaceParameters {
  double stiffness = 1.0;
  double damping = 0.5;
};

struct ClassicalAlgorithmConfig {
  NullspaceParameters nullspace;
  double pseudoinverse_damping = 1.0e-4;
  double jacobian_dot_cutoff_hz = 10.0;
};

struct Se3AlgorithmConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Matrix6d native_apparent_inertia = math::Matrix6d::Identity();
  NullspaceParameters nullspace;
  double pseudoinverse_damping = 1.0e-4;
  double operational_space_damping = 1.0e-4;
  double jacobian_dot_cutoff_hz = 10.0;
};

} // namespace space_assembly_control

namespace space_assembly_control {

/**
 * @brief 传统笛卡尔阻抗算法。
 *
 * 算法层不依赖 ROS，使用真实操作空间惯量计算期望加速度和 Jdot*qdot
 * 动力学前馈，再叠加保持物理单位的笛卡尔阻抗项与零空间姿态项。
 */
class ClassicalImpedanceAlgorithm final : public ImpedanceAlgorithm {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit ClassicalImpedanceAlgorithm(
      const ClassicalAlgorithmConfig &config) noexcept;

  ControllerType type() const noexcept override;
  void reset() noexcept override;
  bool update(const ImpedanceInput &input,
              ImpedanceOutput *output) noexcept override;

private:
  struct State {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Matrix6x7d previous_jacobian = math::Matrix6x7d::Zero();
    math::Matrix6x7d filtered_jacobian_dot = math::Matrix6x7d::Zero();
    bool has_previous_jacobian = false;
  };

  const ClassicalAlgorithmConfig config_;
  const bool config_valid_;
  State state_;
};

} // namespace space_assembly_control

namespace space_assembly_control {

/**
 * @brief SE(3) 李群阻抗算法。
 *
 * 算法层不依赖 ROS，使用 TCP body frame 下的动力学量计算关节力矩命令。
 */
class Se3ImpedanceAlgorithm final : public ImpedanceAlgorithm {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit Se3ImpedanceAlgorithm(const Se3AlgorithmConfig &config) noexcept;

  ControllerType type() const noexcept override;
  void reset() noexcept override;
  bool update(const ImpedanceInput &input,
              ImpedanceOutput *output) noexcept override;

private:
  struct State {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    math::Matrix6x7d previous_body_jacobian = math::Matrix6x7d::Zero();
    math::Matrix6x7d filtered_body_jacobian_dot = math::Matrix6x7d::Zero();
    bool has_previous_body_jacobian = false;
  };

  const Se3AlgorithmConfig config_;
  const bool config_valid_;
  State state_;
};

} // namespace space_assembly_control

#include <Eigen/Core>

namespace space_assembly_control {

struct ComplianceFrameInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix3d current_rotation_base_tcp = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d desired_rotation_base_tcp = Eigen::Matrix3d::Identity();
  math::Matrix6d nominal_stiffness = math::Matrix6d::Identity();
  math::Matrix6d nominal_damping = math::Matrix6d::Identity();
  // 输入值表达在启动时选定的柔顺坐标系，而不是固定的期望工具坐标系。
  math::Vector6d feedforward_wrench_compliance_frame =
      math::Vector6d::Zero();
};

struct ComplianceFrameOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Matrix6d native_stiffness = math::Matrix6d::Identity();
  math::Matrix6d native_damping = math::Matrix6d::Identity();
  math::Vector6d native_feedforward_wrench = math::Vector6d::Zero();
};

class ComplianceFrameAdapter {
public:
  ComplianceFrameAdapter(ControllerType controller_type,
                         ComplianceFrame compliance_frame) noexcept;

  bool adapt(const ComplianceFrameInput &input,
             ComplianceFrameOutput *output) const noexcept;

private:
  using AdaptFunction = bool (*)(const ComplianceFrameInput &,
                                 ComplianceFrameOutput *) noexcept;

  const AdaptFunction adapt_function_;
};

} // namespace space_assembly_control

#include <Eigen/Core>

namespace space_assembly_control {

struct ImpedanceReference {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d desired_transform = Eigen::Matrix4d::Identity();
  math::Vector6d desired_body_twist = math::Vector6d::Zero();
  math::Vector6d desired_body_acceleration = math::Vector6d::Zero();
  // 固定表达在期望 attachment/TCP 坐标轴下。
  math::Vector6d feedforward_wrench_desired_tcp = math::Vector6d::Zero();
  // base/tool 的解释由控制器启动配置固定，运行时不再切换。
  math::Vector6d feedforward_wrench_compliance_frame =
      math::Vector6d::Zero();
  math::Vector7d q_nominal = math::Vector7d::Zero();
};

bool buildImpedanceInput(
    const math::ModelData &model, const ImpedanceReference &reference,
    const math::Matrix6d &nominal_stiffness,
    const math::Matrix6d &nominal_damping, double dt,
    const ComplianceFrameAdapter &adapter, ImpedanceInput *output) noexcept;

bool buildImpedanceInput(
    const math::ModelData &model, const ImpedanceReference &reference,
    const math::Matrix6d &desired_tcp_stiffness,
    const math::Matrix6d &desired_tcp_damping, ControllerType controller_type,
    double dt, ImpedanceInput *output) noexcept;

} // namespace space_assembly_control

#include <memory>
#include <string>

namespace space_assembly_control {

struct AlgorithmProfile;

std::unique_ptr<ImpedanceAlgorithm>
makeImpedanceAlgorithm(const AlgorithmProfile &profile, std::string *detail);

} // namespace space_assembly_control
