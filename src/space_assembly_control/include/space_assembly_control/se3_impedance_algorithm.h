#pragma once

#include "space_assembly_control/impedance_algorithm.h"

namespace space_assembly_control {

/**
 * @brief SE(3) 李群阻抗算法。
 *
 * 算法使用当前 TCP body frame 下的群误差、body twist 和 body Jacobian，
 * 通过 dexp 相关映射构造误差动力学和关节力矩命令。
 */
class Se3ImpedanceAlgorithm final : public ImpedanceAlgorithm {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit Se3ImpedanceAlgorithm(const Se3AlgorithmConfig &config) noexcept;

  ImpedanceAlgorithmType type() const noexcept override;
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
