#include "space_assembly_runtime/trajectory/trajectory_primitives.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace space_assembly_runtime {
namespace trajectory_internal {

namespace {
constexpr double kPi = 3.14159265358979323846;
}

void appendCircle(const CartesianTrajectoryBuilderConfig &config,
                  const YAML::Node &profile,
                  const Eigen::Matrix4d &start_transform,
                  space_assembly_msgs::ReferenceTrajectory *trajectory) {
  const YAML::Node circle = profile["circle"];
  if (!circle || !circle.IsMap()) {
    throw std::runtime_error("circle_xy profile requires a `circle` map");
  }

  const double radius = yamlDoubleOrDefault(circle, "radius", 0.1);
  const double approach_duration =
      yamlDoubleOrDefault(circle, "approach_duration", 5.0);
  const double duration = yamlDoubleOrDefault(circle, "duration", 20.0);
  const double return_duration =
      yamlDoubleOrDefault(circle, "return_duration", 5.0);
  const double revolutions = yamlDoubleOrDefault(circle, "revolutions", 1.0);
  const double start_phase = yamlDoubleOrDefault(circle, "start_phase", 0.0);
  const std::string direction = yamlStringOrDefault(circle, "direction", "ccw");
  const double direction_sign = direction == "cw" ? -1.0 : 1.0;
  if (direction != "cw" && direction != "ccw") {
    throw std::runtime_error("circle.direction must be `cw` or `ccw`");
  }
  if (!std::isfinite(radius) || radius <= 0.0 || !std::isfinite(duration) ||
      duration <= 0.0 || !std::isfinite(revolutions) || revolutions <= 0.0 ||
      !std::isfinite(start_phase)) {
    throw std::runtime_error(
        "circle radius, duration, revolutions and phase must be valid");
  }
  if (!std::isfinite(approach_duration) || approach_duration < 0.0 ||
      !std::isfinite(return_duration) || return_duration < 0.0) {
    throw std::runtime_error(
        "circle approach/return durations must be finite and non-negative");
  }
  if (approach_duration <= 1.0e-9) {
    throw std::runtime_error(
        "circle.approach_duration must be positive to avoid a start pose jump");
  }

  const double dt = resolveTrajectoryDt(config, profile, circle);
  const Eigen::Vector3d center = start_transform.block<3, 1>(0, 3);
  const Eigen::Matrix3d rotation = start_transform.block<3, 3>(0, 0);
  const Eigen::Vector3d local_start(radius * std::cos(start_phase),
                                    radius * std::sin(start_phase), 0.0);
  Eigen::Matrix4d circle_start = start_transform;
  circle_start.block<3, 1>(0, 3) = center + rotation * local_start;

  const DecoupledTrajectory approach({start_transform, circle_start},
                                     {approach_duration});
  const std::size_t approach_steps =
      static_cast<std::size_t>(std::ceil(approach_duration / dt));
  for (std::size_t index = 0; index < approach_steps; ++index) {
    const double time =
        std::min(approach_duration, static_cast<double>(index) * dt);
    trajectory->points.push_back(
        makeTrajectoryPoint(time, approach.sample(time)));
  }

  const std::size_t circle_steps =
      static_cast<std::size_t>(std::ceil(duration / dt));
  for (std::size_t index = 0; index <= circle_steps; ++index) {
    const double local_time =
        index == circle_steps
            ? duration
            : std::min(duration, static_cast<double>(index) * dt);
    const double tau = std::clamp(local_time / duration, 0.0, 1.0);
    const double tau2 = tau * tau;
    const double tau3 = tau2 * tau;
    const double tau4 = tau3 * tau;
    const double alpha = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau4 * tau;
    const double alpha_dot =
        (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / duration;
    const double alpha_ddot =
        (60.0 * tau - 180.0 * tau2 + 120.0 * tau3) / (duration * duration);
    const double phase =
        start_phase + direction_sign * 2.0 * kPi * revolutions * alpha;
    const double phase_dot =
        direction_sign * 2.0 * kPi * revolutions * alpha_dot;
    const double phase_ddot =
        direction_sign * 2.0 * kPi * revolutions * alpha_ddot;

    const Eigen::Vector3d local_position(radius * std::cos(phase),
                                         radius * std::sin(phase), 0.0);
    const Eigen::Vector3d local_first(-radius * std::sin(phase),
                                      radius * std::cos(phase), 0.0);
    const Eigen::Vector3d local_second(-radius * std::cos(phase),
                                       -radius * std::sin(phase), 0.0);
    const Eigen::Vector3d world_velocity = rotation * (local_first * phase_dot);
    const Eigen::Vector3d world_acceleration =
        rotation *
        (local_second * phase_dot * phase_dot + local_first * phase_ddot);

    DecoupledTrajectorySample sample;
    sample.transform = start_transform;
    sample.transform.block<3, 1>(0, 3) = center + rotation * local_position;
    sample.body_twist.head<3>() = rotation.transpose() * world_velocity;
    sample.body_acceleration.head<3>() =
        rotation.transpose() * world_acceleration;
    trajectory->points.push_back(
        makeTrajectoryPoint(approach_duration + local_time, sample));
  }

  if (return_duration > 1.0e-9) {
    const double final_phase =
        start_phase + direction_sign * 2.0 * kPi * revolutions;
    Eigen::Matrix4d circle_end = start_transform;
    circle_end.block<3, 1>(0, 3) =
        center + rotation * Eigen::Vector3d(radius * std::cos(final_phase),
                                            radius * std::sin(final_phase),
                                            0.0);
    const DecoupledTrajectory return_trajectory({circle_end, start_transform},
                                                {return_duration});
    const std::size_t return_steps =
        static_cast<std::size_t>(std::ceil(return_duration / dt));
    const double return_start = approach_duration + duration;
    for (std::size_t index = 1; index <= return_steps; ++index) {
      const double local_time =
          index == return_steps
              ? return_duration
              : std::min(return_duration, static_cast<double>(index) * dt);
      trajectory->points.push_back(makeTrajectoryPoint(
          return_start + local_time, return_trajectory.sample(local_time)));
    }
  }
}

} // namespace trajectory_internal
} // namespace space_assembly_runtime
