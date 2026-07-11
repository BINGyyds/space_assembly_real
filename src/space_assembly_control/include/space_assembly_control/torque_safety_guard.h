#pragma once

#include <space_assembly_control/franka_model.h>

namespace space_assembly_control {

struct TorqueSafetyLimits {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d absolute =
      (math::Vector7d() << 60.0, 60.0, 60.0, 60.0, 10.0, 10.0, 10.0)
          .finished();
  math::Vector7d rate = math::Vector7d::Constant(800.0);
  double max_period = 0.005;
  double rate_period_cap = 0.002;
};

struct TorqueSafetyHardLimits {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d absolute;
  math::Vector7d rate;
};

const TorqueSafetyHardLimits &approvedTorqueSafetyHardLimits() noexcept;

enum class TorqueSafetyStatus {
  kOk,
  kInvalidInput,
  kInvalidPeriod,
  kEmptyInterval,
  kInvalidConfiguration,
  kUninitialized
};

struct TorqueSafetyResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  math::Vector7d command = math::Vector7d::Zero();
  TorqueSafetyStatus status = TorqueSafetyStatus::kInvalidInput;
  bool absolute_saturated = false;
  bool rate_saturated = false;
};

class TorqueSafetyGuard {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  explicit TorqueSafetyGuard(const TorqueSafetyLimits &limits);

  bool valid() const noexcept;
  bool initialize(const math::Vector7d &handoff_torque);
  TorqueSafetyResult previewNormal(const math::Vector7d &desired_torque,
                                   double steady_dt) noexcept;
  bool commitNormalPreview() noexcept;
  void discardNormalPreview() noexcept;
  TorqueSafetyResult applyNormal(const math::Vector7d &desired_torque,
                                 double steady_dt) noexcept;
  TorqueSafetyResult applyEmergencyZero(double steady_dt) noexcept;

 private:
  TorqueSafetyResult
  resultWithStatus(TorqueSafetyStatus status) const noexcept;

  TorqueSafetyLimits limits_;
  math::Vector7d trusted_command_ = math::Vector7d::Zero();
  math::Vector7d pending_command_ = math::Vector7d::Zero();
  bool configuration_valid_ = false;
  bool trusted_ = false;
  bool pending_preview_ = false;
};

}  // namespace space_assembly_control
