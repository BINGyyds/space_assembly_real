#include "space_assembly_planner/decoupled_trajectory.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace space_assembly_planner {

namespace lie = space_assembly_common::lie_group;

namespace {

double clampUnit(double value)
{
    return std::max(0.0, std::min(1.0, value));
}

} // namespace

DecoupledTrajectory::DecoupledTrajectory(const TransformVector& waypoints,
                                         const std::vector<double>& segment_durations)
{
    if (waypoints.size() < 2) {
        throw std::runtime_error("DecoupledTrajectory requires at least two waypoints");
    }
    if (segment_durations.size() != waypoints.size() - 1) {
        throw std::runtime_error("DecoupledTrajectory segment duration count mismatch");
    }

    segments_.reserve(segment_durations.size());
    double segment_start_time = 0.0;
    for (std::size_t index = 0; index < segment_durations.size(); ++index) {
        if (!std::isfinite(segment_durations[index]) || segment_durations[index] <= 0.0) {
            throw std::runtime_error("DecoupledTrajectory segment duration must be finite and positive");
        }

        Segment segment;
        segment.start = waypoints[index];
        segment.goal = waypoints[index + 1];
        segment.position_delta = segment.goal.block<3, 1>(0, 3) - segment.start.block<3, 1>(0, 3);
        segment.duration = segment_durations[index];
        segment.start_time = segment_start_time;

        const Eigen::Matrix3d rotation_start = segment.start.block<3, 3>(0, 0);
        const Eigen::Matrix3d rotation_goal = segment.goal.block<3, 3>(0, 0);
        const Eigen::Vector3d rotation_vector = lie::logRotation(rotation_start.transpose() * rotation_goal);
        segment.rotation_angle = rotation_vector.norm();
        if (segment.rotation_angle > 1.0e-12) {
            segment.rotation_axis = rotation_vector / segment.rotation_angle;
        }

        segments_.push_back(segment);
        segment_start_time += segment.duration;
    }
    total_duration_ = segment_start_time;
}

double DecoupledTrajectory::duration() const { return total_duration_; }

DecoupledTrajectorySample DecoupledTrajectory::sample(double time) const
{
    if (segments_.empty()) {
        throw std::runtime_error("DecoupledTrajectory has no segments");
    }

    const double clamped_time = std::max(0.0, std::min(time, total_duration_));
    const Segment* active_segment = &segments_.back();
    for (const auto& segment : segments_) {
        if (clamped_time <= segment.start_time + segment.duration + 1.0e-12) {
            active_segment = &segment;
            break;
        }
    }

    const double local_time = std::max(0.0, clamped_time - active_segment->start_time);
    const double tau = clampUnit(local_time / active_segment->duration);
    const double tau2 = tau * tau;
    const double tau3 = tau2 * tau;
    const double tau4 = tau3 * tau;
    const double tau5 = tau4 * tau;
    const double alpha = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5;
    const double alpha_dot =
        (30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4) / active_segment->duration;
    const double alpha_ddot =
        (60.0 * tau - 180.0 * tau2 + 120.0 * tau3) /
        (active_segment->duration * active_segment->duration);

    DecoupledTrajectorySample sample;
    sample.transform = Eigen::Matrix4d::Identity();

    const Eigen::Vector3d position_start = active_segment->start.block<3, 1>(0, 3);
    const Eigen::Matrix3d rotation_start = active_segment->start.block<3, 3>(0, 0);
    const Eigen::Vector3d position = position_start + alpha * active_segment->position_delta;
    const Eigen::Matrix3d rotation =
        rotation_start * lie::expRotation(active_segment->rotation_axis *
                                          (alpha * active_segment->rotation_angle));

    sample.transform.block<3, 3>(0, 0) = rotation;
    sample.transform.block<3, 1>(0, 3) = position;

    const Eigen::Vector3d linear_velocity = alpha_dot * active_segment->position_delta;
    const Eigen::Vector3d linear_acceleration = alpha_ddot * active_segment->position_delta;
    const Eigen::Vector3d angular_velocity_body =
        active_segment->rotation_axis * (alpha_dot * active_segment->rotation_angle);
    const Eigen::Vector3d angular_acceleration_body =
        active_segment->rotation_axis * (alpha_ddot * active_segment->rotation_angle);

    sample.spatial_twist.head<3>() = linear_velocity;
    sample.spatial_twist.tail<3>() = rotation * angular_velocity_body;
    sample.spatial_acceleration.head<3>() = linear_acceleration;
    sample.spatial_acceleration.tail<3>() = rotation * angular_acceleration_body;
    sample.finished = time >= total_duration_;
    return sample;
}

} // namespace space_assembly_planner
