#include "space_assembly_control/axial_contact_support.h"

#include <algorithm>
#include <cmath>

namespace space_assembly_control {

AxialContactSupport::AxialContactSupport(AxialContactSupportConfig config)
    : config_(config) {}

bool AxialContactSupport::valid() const noexcept {
  return std::isfinite(config_.weak_force_norm) &&
         std::isfinite(config_.recovered_force_norm) &&
         std::isfinite(config_.high_release_force_norm) &&
         std::isfinite(config_.high_force_norm) &&
         std::isfinite(config_.abort_force_norm) &&
         config_.weak_force_norm >= 0.0 &&
         config_.weak_force_norm < config_.recovered_force_norm &&
         config_.recovered_force_norm < config_.high_release_force_norm &&
         config_.high_release_force_norm < config_.high_force_norm &&
         config_.high_force_norm < config_.abort_force_norm &&
         std::isfinite(config_.weak_dwell) && config_.weak_dwell > 0.0 &&
         std::isfinite(config_.recovered_dwell) &&
         config_.recovered_dwell > 0.0 && std::isfinite(config_.high_dwell) &&
         config_.high_dwell > 0.0 && std::isfinite(config_.insertion_speed) &&
         config_.insertion_speed > 0.0 &&
         std::isfinite(config_.release_speed) && config_.release_speed > 0.0 &&
         std::isfinite(config_.max_insertion_offset) &&
         config_.max_insertion_offset > 0.0 &&
         std::isfinite(config_.max_release_offset) &&
         config_.max_release_offset > 0.0 &&
         std::isfinite(config_.source_timeout) && config_.source_timeout > 0.0;
}

void AxialContactSupport::reset() noexcept {
  state_ = AxialContactSupportState::kUnarmed;
  offset_male_z_ = 0.0;
  clearDwellTimers();
}

bool AxialContactSupport::update(const AxialContactSupportInput &input,
                                 AxialContactSupportOutput *output) noexcept {
  if (output == nullptr || !valid() || !std::isfinite(input.dt) ||
      input.dt < 0.0) {
    return false;
  }
  if (!input.enabled) {
    reset();
    writeOutput(0.0, false, output);
    return true;
  }
  if (!input.measurement_valid || !std::isfinite(input.force_norm) ||
      input.force_norm < 0.0) {
    clearDwellTimers();
    writeOutput(0.0, false, output);
    return true;
  }

  const double force = input.force_norm;
  const bool weak = !input.in_contact || force < config_.weak_force_norm;
  const bool recovered =
      input.in_contact && force >= config_.recovered_force_norm;
  const bool high = force > config_.high_force_norm;
  const bool force_limit_exceeded = force >= config_.abort_force_norm;

  if (force_limit_exceeded) {
    state_ = AxialContactSupportState::kHigh;
    clearDwellTimers();
  } else {
    switch (state_) {
    case AxialContactSupportState::kUnarmed:
      // 首次武装复用接触检测器已完成的1 N迟滞判定，不额外要求达到1.2 N。
      recovered_time_ = input.in_contact && force >= config_.weak_force_norm
                            ? recovered_time_ + input.dt
                            : 0.0;
      if (recovered_time_ >= config_.recovered_dwell) {
        state_ = AxialContactSupportState::kContact;
        clearDwellTimers();
      }
      break;

    case AxialContactSupportState::kContact:
      high_time_ = high ? high_time_ + input.dt : 0.0;
      weak_time_ = weak ? weak_time_ + input.dt : 0.0;
      if (high_time_ >= config_.high_dwell) {
        state_ = AxialContactSupportState::kHigh;
        clearDwellTimers();
      } else if (weak_time_ >= config_.weak_dwell) {
        state_ = AxialContactSupportState::kWeak;
        clearDwellTimers();
      }
      break;

    case AxialContactSupportState::kWeak:
      high_time_ = high ? high_time_ + input.dt : 0.0;
      recovered_time_ = recovered ? recovered_time_ + input.dt : 0.0;
      if (high_time_ >= config_.high_dwell) {
        state_ = AxialContactSupportState::kHigh;
        clearDwellTimers();
      } else if (recovered_time_ >= config_.recovered_dwell) {
        state_ = AxialContactSupportState::kContact;
        clearDwellTimers();
      }
      break;

    case AxialContactSupportState::kHigh:
      recovered_time_ =
          input.in_contact && force <= config_.high_release_force_norm
              ? recovered_time_ + input.dt
              : 0.0;
      weak_time_ = weak ? weak_time_ + input.dt : 0.0;
      if (weak_time_ >= config_.weak_dwell) {
        state_ = AxialContactSupportState::kWeak;
        clearDwellTimers();
      } else if (recovered_time_ >= config_.recovered_dwell) {
        state_ = AxialContactSupportState::kContact;
        clearDwellTimers();
      }
      break;
    }
  }

  double velocity = 0.0;
  if (state_ == AxialContactSupportState::kWeak) {
    velocity = -config_.insertion_speed;
  } else if (state_ == AxialContactSupportState::kHigh) {
    velocity = config_.release_speed;
  }
  offset_male_z_ = std::max(-config_.max_insertion_offset,
                            std::min(config_.max_release_offset,
                                     offset_male_z_ + velocity * input.dt));
  if ((offset_male_z_ <= -config_.max_insertion_offset && velocity < 0.0) ||
      (offset_male_z_ >= config_.max_release_offset && velocity > 0.0)) {
    velocity = 0.0;
  }
  writeOutput(velocity, force_limit_exceeded, output);
  return true;
}

void AxialContactSupport::clearDwellTimers() noexcept {
  weak_time_ = 0.0;
  recovered_time_ = 0.0;
  high_time_ = 0.0;
}

void AxialContactSupport::writeOutput(
    double velocity, bool force_limit_exceeded,
    AxialContactSupportOutput *output) const noexcept {
  output->state = state_;
  output->offset_male_z = offset_male_z_;
  output->velocity_male_z = velocity;
  output->force_limit_exceeded = force_limit_exceeded;
}

const char *
axialContactSupportStateName(AxialContactSupportState state) noexcept {
  switch (state) {
  case AxialContactSupportState::kUnarmed:
    return "unarmed";
  case AxialContactSupportState::kContact:
    return "contact";
  case AxialContactSupportState::kWeak:
    return "weak";
  case AxialContactSupportState::kHigh:
    return "high";
  }
  return "unknown";
}

} // namespace space_assembly_control
