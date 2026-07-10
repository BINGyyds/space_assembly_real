#include "space_assembly_runtime/trajectory/trajectory_primitives.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <space_assembly_common/transformations.h>

namespace space_assembly_runtime {
namespace trajectory_internal {

namespace {

namespace lie = space_assembly_common::lie_group;
namespace transformations = space_assembly_common::transformations;
constexpr double kPi = 3.14159265358979323846;

struct SpiralOptions {
  double approach_z = 0.02;
  double approach_duration = 4.0;
  double stage1_duration = 4.0;
  double stage2_duration = 6.0;
  double return_duration = 4.0;
  double stage1_z = 0.001;
  double stage2_z = 0.0;
  double stage1_radius = 0.06;
  double stage2_radius = 0.02;
  double frequency = 0.4;
  Eigen::Vector3d stage1_rotation_amplitude =
      Eigen::Vector3d::Constant(0.174533);
  Eigen::Vector3d stage2_rotation_amplitude =
      Eigen::Vector3d(0.104720, 0.104720, 0.174533);
  Eigen::Vector3d rotation_frequency = Eigen::Vector3d(0.4, 0.4, 0.5);
  Eigen::Vector3d rotation_phase = Eigen::Vector3d::Zero();
  double phase = 0.0;
  double dt = 0.005;
};

SpiralOptions parseOptions(const CartesianTrajectoryBuilderConfig &config,
                           const YAML::Node &profile) {
  const YAML::Node spiral = profile["spiral"];
  if (!spiral || !spiral.IsMap()) {
    throw std::runtime_error(
        "spiral_exploration profile requires a `spiral` map");
  }
  if (yamlBoolOrDefault(spiral, "random_phase", false)) {
    throw std::runtime_error("spiral.random_phase=true is not supported for "
                             "reproducible real-robot runs");
  }

  SpiralOptions output;
  output.approach_z =
      yamlDoubleOrDefault(spiral, "approach_z", output.approach_z);
  output.approach_duration = yamlDoubleOrDefault(spiral, "approach_duration",
                                                 output.approach_duration);
  output.stage1_duration =
      yamlDoubleOrDefault(spiral, "stage1_duration", output.stage1_duration);
  output.stage2_duration =
      yamlDoubleOrDefault(spiral, "stage2_duration", output.stage2_duration);
  output.return_duration =
      yamlDoubleOrDefault(spiral, "return_duration", output.return_duration);
  output.stage1_z = yamlDoubleOrDefault(spiral, "stage1_z", output.stage1_z);
  output.stage2_z = yamlDoubleOrDefault(spiral, "stage2_z", output.stage2_z);
  output.stage1_radius =
      yamlDoubleOrDefault(spiral, "stage1_radius", output.stage1_radius);
  output.stage2_radius =
      yamlDoubleOrDefault(spiral, "stage2_radius", output.stage2_radius);
  output.frequency =
      yamlDoubleOrDefault(spiral, "spiral_frequency", output.frequency);
  output.phase = yamlDoubleOrDefault(spiral, "spiral_phase", output.phase);
  output.dt = resolveTrajectoryDt(config, profile, spiral);
  if (spiral["stage1_rotation_amplitude"]) {
    output.stage1_rotation_amplitude =
        yamlVector3(spiral["stage1_rotation_amplitude"],
                    "spiral.stage1_rotation_amplitude");
  }
  if (spiral["stage2_rotation_amplitude"]) {
    output.stage2_rotation_amplitude =
        yamlVector3(spiral["stage2_rotation_amplitude"],
                    "spiral.stage2_rotation_amplitude");
  }
  if (spiral["rotation_frequency"]) {
    output.rotation_frequency =
        yamlVector3(spiral["rotation_frequency"], "spiral.rotation_frequency");
  }
  if (spiral["rotation_phase"]) {
    output.rotation_phase =
        yamlVector3(spiral["rotation_phase"], "spiral.rotation_phase");
  }

  if (!std::isfinite(output.approach_duration) ||
      output.approach_duration < 0.0 ||
      !std::isfinite(output.return_duration) || output.return_duration < 0.0 ||
      !std::isfinite(output.stage1_duration) || output.stage1_duration <= 0.0 ||
      !std::isfinite(output.stage2_duration) || output.stage2_duration <= 0.0) {
    throw std::runtime_error("spiral durations are invalid");
  }
  if (std::abs(output.approach_z) > 1.0e-12 &&
      output.approach_duration <= 1.0e-9) {
    throw std::runtime_error("spiral.approach_duration must be positive when "
                             "approach_z is non-zero");
  }
  if (!std::isfinite(output.stage1_radius) || output.stage1_radius < 0.0 ||
      !std::isfinite(output.stage2_radius) || output.stage2_radius < 0.0 ||
      !std::isfinite(output.frequency) || !std::isfinite(output.phase) ||
      !output.stage1_rotation_amplitude.allFinite() ||
      !output.stage2_rotation_amplitude.allFinite() ||
      !output.rotation_frequency.allFinite() ||
      !output.rotation_phase.allFinite()) {
    throw std::runtime_error(
        "spiral parameters must be finite and radii non-negative");
  }
  return output;
}

Eigen::Matrix4d sampleTransform(const Eigen::Matrix4d &reference,
                                const SpiralOptions &options, double elapsed) {
  const double exploration_duration =
      options.stage1_duration + options.stage2_duration;
  double radius = 0.0;
  double z = 0.0;
  Eigen::Vector3d amplitude = Eigen::Vector3d::Zero();
  if (elapsed < options.stage1_duration) {
    const double blend = quinticBlend(elapsed / options.stage1_duration);
    radius = options.stage1_radius * blend;
    z = options.approach_z + blend * (options.stage1_z - options.approach_z);
    amplitude = options.stage1_rotation_amplitude * blend;
  } else {
    const double blend = quinticBlend((elapsed - options.stage1_duration) /
                                      options.stage2_duration);
    radius = options.stage1_radius +
             blend * (options.stage2_radius - options.stage1_radius);
    z = options.stage1_z + blend * (options.stage2_z - options.stage1_z);
    amplitude = options.stage1_rotation_amplitude +
                blend * (options.stage2_rotation_amplitude -
                         options.stage1_rotation_amplitude);
  }

  const double phase_time =
      exploration_duration * quinticBlend(elapsed / exploration_duration);
  const double phase =
      options.phase + 2.0 * kPi * options.frequency * phase_time;
  const Eigen::Vector3d rotation_phase =
      2.0 * kPi * options.rotation_frequency * phase_time +
      options.rotation_phase;
  const Eigen::Vector3d rpy(amplitude.x() * std::sin(rotation_phase.x()),
                            amplitude.y() * std::sin(rotation_phase.y()),
                            amplitude.z() * std::sin(rotation_phase.z()));

  Eigen::Matrix4d relative = Eigen::Matrix4d::Identity();
  relative.block<3, 3>(0, 0) = rotationFromRollPitchYaw(rpy);
  relative.block<3, 1>(0, 3) =
      Eigen::Vector3d(radius * std::cos(phase), radius * std::sin(phase), z);
  return reference * relative;
}

} // namespace

void appendSpiral(const CartesianTrajectoryBuilderConfig &config,
                  const YAML::Node &profile,
                  const Eigen::Matrix4d &start_transform,
                  space_assembly_msgs::ReferenceTrajectory *trajectory) {
  const SpiralOptions options = parseOptions(config, profile);
  const double exploration_duration =
      options.stage1_duration + options.stage2_duration;

  Eigen::Matrix4d approach_transform = start_transform;
  approach_transform.block<3, 1>(0, 3) +=
      start_transform.block<3, 3>(0, 0) *
      Eigen::Vector3d(0.0, 0.0, options.approach_z);
  if (options.approach_duration > 1.0e-9) {
    const DecoupledTrajectory approach({start_transform, approach_transform},
                                       {options.approach_duration});
    const std::size_t steps = static_cast<std::size_t>(
        std::ceil(options.approach_duration / options.dt));
    for (std::size_t index = 0; index < steps; ++index) {
      const double time = std::min(options.approach_duration,
                                   static_cast<double>(index) * options.dt);
      trajectory->points.push_back(
          makeTrajectoryPoint(time, approach.sample(time)));
    }
  }

  const std::size_t steps =
      static_cast<std::size_t>(std::ceil(exploration_duration / options.dt));
  std::vector<double> times;
  std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>
      transforms;
  times.reserve(steps + 1);
  transforms.reserve(steps + 1);
  for (std::size_t index = 0; index <= steps; ++index) {
    const double time = index == steps
                            ? exploration_duration
                            : std::min(exploration_duration,
                                       static_cast<double>(index) * options.dt);
    times.push_back(time);
    transforms.push_back(sampleTransform(start_transform, options, time));
  }

  std::vector<lie::Vector6d> world_twists(times.size(), lie::Vector6d::Zero());
  std::vector<lie::Vector6d> world_accelerations(times.size(),
                                                 lie::Vector6d::Zero());
  for (std::size_t index = 1; index + 1 < times.size(); ++index) {
    const double dt = times[index + 1] - times[index - 1];
    world_twists[index].head<3>() = (transforms[index + 1].block<3, 1>(0, 3) -
                                     transforms[index - 1].block<3, 1>(0, 3)) /
                                    dt;
    world_twists[index].tail<3>() = angularVelocityFromFiniteDifference(
        transforms[index - 1].block<3, 3>(0, 0),
        transforms[index].block<3, 3>(0, 0),
        transforms[index + 1].block<3, 3>(0, 0), dt);
  }
  for (std::size_t index = 1; index + 1 < times.size(); ++index) {
    const double dt = times[index + 1] - times[index - 1];
    world_accelerations[index] =
        (world_twists[index + 1] - world_twists[index - 1]) / dt;
  }

  for (std::size_t index = 0; index < times.size(); ++index) {
    DecoupledTrajectorySample sample;
    sample.transform = transforms[index];
    const Eigen::Matrix3d rotation = sample.transform.block<3, 3>(0, 0);
    sample.body_twist = transformations::bodyGeometricTwistFromWorld(
        sample.transform, world_twists[index]);
    sample.body_acceleration.head<3>() =
        rotation.transpose() * world_accelerations[index].head<3>() -
        sample.body_twist.tail<3>().cross(sample.body_twist.head<3>());
    sample.body_acceleration.tail<3>() =
        rotation.transpose() * world_accelerations[index].tail<3>();
    trajectory->points.push_back(
        makeTrajectoryPoint(options.approach_duration + times[index], sample));
  }

  if (options.return_duration > 1.0e-9) {
    const DecoupledTrajectory return_trajectory(
        {transforms.back(), start_transform}, {options.return_duration});
    const std::size_t return_steps = static_cast<std::size_t>(
        std::ceil(options.return_duration / options.dt));
    const double return_start =
        options.approach_duration + exploration_duration;
    for (std::size_t index = 1; index <= return_steps; ++index) {
      const double time =
          index == return_steps
              ? options.return_duration
              : std::min(options.return_duration,
                         static_cast<double>(index) * options.dt);
      trajectory->points.push_back(makeTrajectoryPoint(
          return_start + time, return_trajectory.sample(time)));
    }
  }
}

} // namespace trajectory_internal
} // namespace space_assembly_runtime
