#pragma once

#include "space_assembly_control/impedance_algorithm.h"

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
