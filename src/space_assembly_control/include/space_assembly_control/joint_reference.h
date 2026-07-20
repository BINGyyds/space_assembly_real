#pragma once

#include "space_assembly_control/control_types.h"

namespace space_assembly_control {

/** @brief 关节位置参考的最小合法范围。 */
struct JointReferenceLimiterConfig {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d position_lower = math::Vector7d::Constant(-1.0);
  math::Vector7d position_upper = math::Vector7d::Constant(1.0);
};

struct JointReferenceLimiterInput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d desired_velocity = math::Vector7d::Zero();
  double dt = 0.001;
};

struct JointReferenceLimiterOutput {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d position = math::Vector7d::Zero();
};

/** @brief 积分关节速度并将位置保持在合法范围内。 */
class JointReferenceLimiter {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit JointReferenceLimiter(
      const JointReferenceLimiterConfig &config) noexcept;

  bool valid() const noexcept;
  bool reset(const math::Vector7d &initial_position) noexcept;
  bool update(const JointReferenceLimiterInput &input,
              JointReferenceLimiterOutput *output) noexcept;

private:
  JointReferenceLimiterConfig config_;
  math::Vector7d position_ = math::Vector7d::Zero();
  bool config_valid_ = false;
  bool initialized_ = false;
};

} // namespace space_assembly_control
