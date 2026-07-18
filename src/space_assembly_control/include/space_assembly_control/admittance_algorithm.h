#pragma once

#include <cstdint>

#include <Eigen/Core>

#include "space_assembly_control/franka_model.h"

namespace space_assembly_control {

/** @brief 最小导纳控制器支持的两种算法。 */
enum class AdmittanceAlgorithmType : std::uint8_t {
  kDecoupled = 0,
  kSe3 = 1,
};

/** @brief 导纳动力学、wrench 处理和积分限制参数。 */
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
  math::Vector6d wrench_limit = math::Vector6d::Ones();
  double wrench_filter_cutoff_hz = 20.0;
  math::Vector6d position_limit = math::Vector6d::Ones();
  math::Vector6d velocity_limit = math::Vector6d::Ones();
  math::Vector6d acceleration_limit = math::Vector6d::Ones();
  double integration_max_step = 0.001;
  double freeze_period = 0.02;
};

/** @brief 单周期导纳输入；wrench 表达在启动时锁存的 TCP 坐标系。 */
struct AdmittanceInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d nominal_transform = Eigen::Matrix4d::Identity();
  math::Vector6d measured_wrench_nominal_frame = math::Vector6d::Zero();
  bool wrench_valid = false;
  double dt = 0.001;
};

/** @brief 微分 IK 需要的最小虚拟 TCP 输出。 */
struct AdmittanceOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d admitted_transform = Eigen::Matrix4d::Identity();
  math::Vector6d admitted_body_twist = math::Vector6d::Zero();
};

/**
 * @brief 固定 TCP 平衡点下的最小导纳算法。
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
  bool update(const AdmittanceInput &input,
              AdmittanceOutput *output) noexcept;

private:
  AdmittanceAlgorithmConfig config_;
  math::Vector6d displacement_ = math::Vector6d::Zero();
  math::Vector6d velocity_ = math::Vector6d::Zero();
  math::Vector6d filtered_wrench_ = math::Vector6d::Zero();
  bool config_valid_ = false;
};

} // namespace space_assembly_control
