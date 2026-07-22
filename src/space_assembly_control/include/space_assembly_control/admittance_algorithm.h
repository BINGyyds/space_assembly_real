#pragma once

#include <cstdint>

#include <Eigen/Core>

#include "space_assembly_control/control_types.h"

namespace space_assembly_control {

/** @brief 最小导纳控制器支持的两种算法。 */
enum class AdmittanceAlgorithmType : std::uint8_t {
  kDecoupled = 0,
  kSe3 = 1,
};

/** @brief 导纳动力学、wrench 处理和数值积分参数。 */
struct AdmittanceAlgorithmConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  AdmittanceAlgorithmType type = AdmittanceAlgorithmType::kDecoupled;
  math::Matrix6d virtual_inertia = math::Matrix6d::Identity();
  math::Matrix6d damping = math::Matrix6d::Identity();
  math::Matrix6d stiffness = math::Matrix6d::Identity();
  math::Vector6d select = math::Vector6d::Ones();
  math::Vector6d wrench_sign = math::Vector6d::Ones();
  math::Vector6d wrench_reference = math::Vector6d::Zero();
  math::Vector6d wrench_deadzone = math::Vector6d::Zero();
  double wrench_loss_decay_time_constant = 0.008;
  double integration_max_step = 0.001;
  double freeze_period = 0.02;
};

/** @brief 单周期导纳输入；wrench 表达在当前 reference attachment frame。 */
struct AdmittanceInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d transform_base_reference_attachment =
      Eigen::Matrix4d::Identity();
  math::Vector6d reference_body_twist = math::Vector6d::Zero();
  math::Vector6d measured_wrench_reference_frame = math::Vector6d::Zero();
  bool wrench_valid = false;
  double dt = 0.001;
};

/** @brief 微分 IK 需要的最小虚拟 TCP 输出。 */
struct AdmittanceOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d transform_base_compliant_attachment =
      Eigen::Matrix4d::Identity();
  math::Vector6d compliant_body_twist = math::Vector6d::Zero();
};

/**
 * @brief 静态或时变 attachment reference 下的最小导纳算法。
 *
 * decoupled 使用六个独立二阶方程；se3 在同一状态上加入 SE(3)
 * dexp/dexp_dot 映射。类不依赖 ROS 或 Franka handle。
 */
class AdmittanceAlgorithm {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit AdmittanceAlgorithm(
      const AdmittanceAlgorithmConfig &config) noexcept;

  bool valid() const noexcept;
  AdmittanceAlgorithmType type() const noexcept;
  void reset() noexcept;
  bool update(const AdmittanceInput &input, AdmittanceOutput *output) noexcept;

private:
  AdmittanceAlgorithmConfig config_;
  math::Vector6d lambda_delta_ = math::Vector6d::Zero();
  math::Vector6d lambda_delta_dot_ = math::Vector6d::Zero();
  math::Vector6d last_applied_wrench_ = math::Vector6d::Zero();
  bool config_valid_ = false;
};

} // namespace space_assembly_control
