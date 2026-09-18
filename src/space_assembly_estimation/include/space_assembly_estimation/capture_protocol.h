#pragma once

#include <Eigen/Geometry>
#include <cmath>
#include <algorithm>
#include <cstdint>

namespace space_assembly_estimation {

// Height and the descent axis belong to the frozen visual-prior frame. Only
// lateral position and orientation come from the adopted (possibly corrected)
// target; setting z in each method's own target frame would change the plane.
inline Eigen::Matrix4d preCapturePose(const Eigen::Matrix4d& prior,
                                     const Eigen::Matrix4d& adopted,
                                     double height) {
  Eigen::Matrix4d local = prior.inverse() * adopted;
  local(2, 3) = height;
  return prior * local;
}

// All methods return to exactly the same visual-prior pose before the clock starts.
inline Eigen::Matrix4d commonPreCapturePose(const Eigen::Matrix4d& prior, double height) {
  return preCapturePose(prior, prior, height);
}

// Contact selects the adjustment start, never its global deadline.
inline double remainingCaptureBudget(double elapsed, double execute_duration) {
  return std::max(0.0, execute_duration - elapsed);
}

// A new final descent owns a fresh gate. Exploration contacts, stale samples,
// duplicate force packets, and isolated threshold crossings cannot start its
// capture clock. Once confirmed, subsequent contact loss never resets the clock.
class FinalContactGate {
 public:
  void begin(double stamp, double force_threshold, double debounce) {
    start_ = stamp;
    threshold_ = force_threshold;
    debounce_ = debounce;
    candidate_ = last_stamp_ = -1.;
    last_sequence_ = 0;
    seen_ = confirmed_ = false;
  }

  bool observe(double now, double force_stamp, double pose_stamp,
               std::uint64_t sequence, double directed_force) {
    if (confirmed_) return true;
    if (!std::isfinite(now) || !std::isfinite(force_stamp) ||
        !std::isfinite(pose_stamp) || !std::isfinite(directed_force) ||
        force_stamp <= start_ || pose_stamp <= start_ ||
        now - force_stamp > 0.1 || now - pose_stamp > 0.1 ||
        force_stamp - now > 0.001 || pose_stamp - now > 0.001) {
      candidate_ = -1.;
      return false;
    }
    if (seen_ && (sequence <= last_sequence_ || force_stamp <= last_stamp_))
      return false;
    if (seen_ && force_stamp - last_stamp_ > 0.1) candidate_ = -1.;
    seen_ = true;
    last_sequence_ = sequence;
    last_stamp_ = force_stamp;
    if (directed_force < threshold_) {
      candidate_ = -1.;
      return false;
    }
    if (candidate_ < 0.) candidate_ = force_stamp;
    confirmed_ = force_stamp - candidate_ >= debounce_;
    return confirmed_;
  }

 private:
  double start_{0.}, threshold_{0.8}, debounce_{0.05};
  double candidate_{-1.}, last_stamp_{-1.};
  std::uint64_t last_sequence_{0};
  bool seen_{false}, confirmed_{false};
};

}  // namespace space_assembly_estimation
