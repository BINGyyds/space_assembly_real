#pragma once

#include "space_assembly_control/impedance_algorithm.h"

namespace space_assembly_control {

/**
 * @brief 传统笛卡尔阻抗算法。
 *
 * 算法使用 base/world 几何位姿误差、twist 和 Jacobian，结合真实操作空间
 * 惯量、期望加速度与 Jdot*qdot 生成任务力矩，再叠加零空间和科氏力矩。
 */
class ClassicalImpedanceAlgorithm final : public ImpedanceAlgorithm {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit ClassicalImpedanceAlgorithm(
      const ClassicalAlgorithmConfig &config) noexcept;

  ImpedanceAlgorithmType type() const noexcept override;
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
