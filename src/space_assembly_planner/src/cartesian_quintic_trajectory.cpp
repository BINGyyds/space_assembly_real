#include "space_assembly_planner/cartesian_quintic_trajectory.h"

#include <algorithm>
#include <stdexcept>

namespace space_assembly_planner {

namespace lie = space_assembly_common::lie_group;

CartesianQuinticTrajectory::CartesianQuinticTrajectory(const Eigen::Matrix4d& start_transform,
                                                       const lie::Vector6d& delta_body,
                                                       double duration)
    : start_transform_(start_transform),
      delta_body_(delta_body),
      duration_(duration)
{
    if (duration_ <= 0.0) {
        throw std::invalid_argument("CartesianQuinticTrajectory duration must be positive");
    }
}

CartesianTrajectorySample CartesianQuinticTrajectory::sample(double time_from_start) const
{
    const double time = std::max(0.0, std::min(time_from_start, duration_));
    const double tau = time / duration_;
    const bool finished = time_from_start >= duration_;

    const double alpha =
        finished ? 1.0 : 10.0 * tau * tau * tau - 15.0 * tau * tau * tau * tau +
                             6.0 * tau * tau * tau * tau * tau;
    const double alpha_dot =
        finished ? 0.0 : (30.0 * tau * tau - 60.0 * tau * tau * tau +
                          30.0 * tau * tau * tau * tau) /
                             duration_;
    const double alpha_ddot =
        finished ? 0.0 : (60.0 * tau - 180.0 * tau * tau + 120.0 * tau * tau * tau) /
                             (duration_ * duration_);

    const lie::Vector6d tangent = alpha * delta_body_;
    const lie::Vector6d tangent_dot = alpha_dot * delta_body_;
    const lie::Vector6d tangent_ddot = alpha_ddot * delta_body_;

    CartesianTrajectorySample sample;
    sample.transform = start_transform_ * lie::expTransform(tangent);
    sample.body_twist = lie::dexpTransform(tangent) * tangent_dot;
    sample.body_acceleration =
        lie::dexpTransform(tangent) * tangent_ddot + lie::dexpDotTransform(tangent, tangent_dot) * tangent_dot;
    sample.finished = finished;
    return sample;
}

double CartesianQuinticTrajectory::duration() const
{
    return duration_;
}

}  // namespace space_assembly_planner
