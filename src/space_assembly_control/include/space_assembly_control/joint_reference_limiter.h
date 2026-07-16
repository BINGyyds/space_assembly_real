#pragma once

#include "space_assembly_control/franka_model.h"

namespace space_assembly_control {

/** @brief 连续关节位置参考的运动学软限制。 */
struct JointReferenceLimiterConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d position_lower = math::Vector7d::Constant(-1.0);
  math::Vector7d position_upper = math::Vector7d::Constant(1.0);
  math::Vector7d velocity_limit = math::Vector7d::Ones();
  math::Vector7d acceleration_limit = math::Vector7d::Ones();
  math::Vector7d jerk_limit = math::Vector7d::Ones();
  math::Vector7d position_step_limit = math::Vector7d::Ones();
  math::Vector7d tracking_error_slowdown_start = math::Vector7d::Constant(0.1);
  math::Vector7d tracking_error_limit = math::Vector7d::Constant(0.2);
  double freeze_period = 0.02;
};

struct JointReferenceLimiterInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d measured_position = math::Vector7d::Zero();
  math::Vector7d desired_velocity = math::Vector7d::Zero();
  double dt = 0.001;
};

struct JointReferenceLimiterOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d position = math::Vector7d::Zero();
  math::Vector7d velocity = math::Vector7d::Zero();
  math::Vector7d acceleration = math::Vector7d::Zero();
  math::Vector7d jerk = math::Vector7d::Zero();
  bool velocity_saturated = false;
  bool acceleration_saturated = false;
  bool jerk_saturated = false;
  bool step_saturated = false;
  bool position_saturated = false;
  bool tracking_error_limited = false;
  bool period_frozen = false;
};

/** @brief 对积分关节参考实施速度、加速度、jerk 和位置连续限制。 */
class JointReferenceLimiter {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit JointReferenceLimiter(
      const JointReferenceLimiterConfig &config) noexcept;

  bool valid() const noexcept;
  bool reset(const math::Vector7d &commanded_position) noexcept;
  bool update(const JointReferenceLimiterInput &input,
              JointReferenceLimiterOutput *output) noexcept;

private:
  JointReferenceLimiterConfig config_;
  math::Vector7d position_ = math::Vector7d::Zero();
  math::Vector7d velocity_ = math::Vector7d::Zero();
  math::Vector7d acceleration_ = math::Vector7d::Zero();
  bool config_valid_ = false;
  bool initialized_ = false;
};

} // namespace space_assembly_control
