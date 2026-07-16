#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include <Eigen/Cholesky>
#include <Eigen/Core>

#include "space_assembly_control/franka_model.h"

namespace space_assembly_control {

/** @brief 控制器启动时选择的阻抗算法类型。 */
enum class ImpedanceAlgorithmType : std::uint8_t {
  kClassicalImpedance = 0,
  kSe3Impedance = 1,
};

namespace fixed_size_solver_checks {

constexpr double kMinimumPivotRatio = 1.0e-10;
constexpr double kResidualTolerance = 1.0e-8;

/**
 * @brief 用固定尺寸 LDLT 求解对称正定线性系统并检查条件与残差。
 * @param matrix 系数矩阵。
 * @param rhs 右端项。
 * @param solution 成功时写入解。
 * @return 矩阵正定、条件和残差均满足要求时返回 true。
 */
template <typename MatrixType, typename RhsType>
bool solvePositiveDefinite(const MatrixType &matrix, const RhsType &rhs,
                           RhsType *solution) noexcept {
  static_assert(MatrixType::RowsAtCompileTime != Eigen::Dynamic,
                "fixed-size matrix required");
  static_assert(MatrixType::ColsAtCompileTime == MatrixType::RowsAtCompileTime,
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
         residual_norm <= kResidualTolerance * std::max(1.0, rhs_norm);
}

} // namespace fixed_size_solver_checks

/**
 * @brief 单个控制周期传入阻抗算法的完整输入。
 *
 * native_* 量已经由 controller 输入构造层转换到所选算法的原生坐标：
 * classical 使用 base/world，SE(3) 使用当前 TCP body frame。
 */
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

/** @brief 阻抗算法输出的关节力矩与诊断中间量。 */
struct ImpedanceOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d torque = math::Vector7d::Zero();
  math::Vector6d error = math::Vector6d::Zero();
  math::Vector6d error_dot = math::Vector6d::Zero();
  math::Vector7d task_torque = math::Vector7d::Zero();
  math::Vector7d nullspace_torque = math::Vector7d::Zero();
  math::Vector6d jacobian_dot_q_dot = math::Vector6d::Zero();
};

/** @brief 实时阻抗算法统一接口。 */
class ImpedanceAlgorithm {
public:
  virtual ~ImpedanceAlgorithm() = default;
  virtual ImpedanceAlgorithmType type() const noexcept = 0;
  virtual void reset() noexcept = 0;
  virtual bool update(const ImpedanceInput &input,
                      ImpedanceOutput *output) noexcept = 0;
};

/** @brief 关节零空间姿态保持参数。 */
struct NullspaceParameters {
  double stiffness = 1.0;
  double damping = 0.5;
};

/** @brief 传统笛卡尔阻抗算法参数。 */
struct ClassicalAlgorithmConfig {
  NullspaceParameters nullspace;
  double pseudoinverse_damping = 1.0e-4;
  /** @brief Jacobian 数值微分低通截止频率；设为 0 时禁用 Jdot*qdot 补偿。 */
  double jacobian_dot_cutoff_hz = 10.0;
};

/** @brief SE(3) 李群阻抗算法参数。 */
struct Se3AlgorithmConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Matrix6d native_apparent_inertia = math::Matrix6d::Identity();
  NullspaceParameters nullspace;
  double pseudoinverse_damping = 1.0e-4;
  double operational_space_damping = 1.0e-4;
  /** @brief body Jacobian 数值微分低通截止频率；设为 0 时禁用 Jdot*qdot 补偿。
   */
  double jacobian_dot_cutoff_hz = 10.0;
};

} // namespace space_assembly_control
