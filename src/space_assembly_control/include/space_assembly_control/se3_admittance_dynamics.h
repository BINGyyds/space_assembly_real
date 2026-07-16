#pragma once

#include <cstdint>

#include <Eigen/Core>

#include "space_assembly_control/franka_model.h"

namespace space_assembly_control {

/** @brief SE(3) 导纳方程的运行模式。 */
enum class AdmittanceMode : std::uint8_t {
  kSimplified = 0,
  kCommutative = 1,
};

/** @brief 导纳虚拟动力学、wrench 处理和积分限制参数。 */
struct AdmittanceDynamicsConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  AdmittanceMode mode = AdmittanceMode::kSimplified;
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

/** @brief 单周期导纳输入；所有六维量均沿当前名义期望 TCP 轴表达。 */
struct AdmittanceDynamicsInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d nominal_transform = Eigen::Matrix4d::Identity();
  math::Vector6d nominal_body_twist = math::Vector6d::Zero();
  /** @brief 已转换到名义期望 TCP 坐标系，但尚未做符号修正的测量 wrench。 */
  math::Vector6d measured_wrench_desired_frame = math::Vector6d::Zero();
  /** @brief 当前轨迹点要求的接触 wrench；不受传感器符号参数影响。 */
  math::Vector6d trajectory_wrench_reference_desired_frame =
      math::Vector6d::Zero();
  /** @brief wrench 新鲜度缩放，1 为正常，0 为完全失效。 */
  double wrench_scale = 1.0;
  double dt = 0.001;
  bool integrate = true;
};

/** @brief 导纳状态、虚拟 TCP 状态和本周期限幅诊断。 */
struct AdmittanceDynamicsOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  Eigen::Matrix4d admitted_transform = Eigen::Matrix4d::Identity();
  math::Vector6d admitted_body_twist = math::Vector6d::Zero();
  math::Vector6d processed_wrench = math::Vector6d::Zero();
  math::Vector6d lambda = math::Vector6d::Zero();
  math::Vector6d lambda_dot = math::Vector6d::Zero();
  math::Vector6d lambda_ddot = math::Vector6d::Zero();
  bool wrench_saturated = false;
  bool position_saturated = false;
  bool velocity_saturated = false;
  bool acceleration_saturated = false;
  bool period_frozen = false;
};

/**
 * @brief 相对名义 TCP 轨迹积分 SE(3) 导纳偏移。
 *
 * 类不依赖 ROS 或 Franka handle，可在非实时单元测试中使用。update 采用事务式
 * 状态提交：数值求解失败时保留上一个合法状态。
 */
class Se3AdmittanceDynamics {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit Se3AdmittanceDynamics(
      const AdmittanceDynamicsConfig &config) noexcept;

  bool valid() const noexcept;
  void reset() noexcept;

  /**
   * @brief 更换名义轨迹时保持虚拟 TCP 位姿和速度连续。
   */
  bool rebase(const Eigen::Matrix4d &new_nominal_transform,
              const math::Vector6d &new_nominal_body_twist,
              const Eigen::Matrix4d &old_admitted_transform,
              const math::Vector6d &old_admitted_body_twist) noexcept;

  bool update(const AdmittanceDynamicsInput &input,
              AdmittanceDynamicsOutput *output) noexcept;

private:
  AdmittanceDynamicsConfig config_;
  math::Vector6d lambda_ = math::Vector6d::Zero();
  math::Vector6d lambda_dot_ = math::Vector6d::Zero();
  math::Vector6d lambda_ddot_ = math::Vector6d::Zero();
  math::Vector6d filtered_wrench_ = math::Vector6d::Zero();
  bool config_valid_ = false;
};

} // namespace space_assembly_control
