#pragma once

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
