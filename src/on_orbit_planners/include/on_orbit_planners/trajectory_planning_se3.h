#pragma once

#include "on_orbit_planners/trajectory_planning_opti.h"   // For TrajectoryPointState
#include <Eigen/Dense>
#include <memory>
#include <toppra/parametrizer.hpp>
#include <toppra/toppra.hpp>
#include <vector>

namespace on_orbit_planners {

class TrajectoryPlannerSE3
{
public:
    TrajectoryPlannerSE3(const std::vector<Eigen::Vector3d>& position_waypoints,
                         const std::vector<Eigen::Matrix3d>& orientation_waypoints,
                         const std::vector<double>&          segment_v_max,
                         const std::vector<double>&          segment_w_max,
                         const std::vector<double>&          segment_a_max,
                         const std::vector<double>&          segment_alpha_max);

    TrajectoryPointState        getState(double t) const;
    double                      getTotalDuration() const { return total_duration; }
    const std::vector<double>&  getSegmentDurations() const { return segment_durations_; }
    bool                        computeTrajectory();

private:
    std::vector<Eigen::Matrix4d> poses;
    std::vector<double>          segment_v_max_;
    std::vector<double>          segment_w_max_;
    std::vector<double>          segment_a_max_;
    std::vector<double>          segment_alpha_max_;
    std::vector<double>          segment_durations_;
    double                       total_duration;

    struct Segment
    {
        Eigen::Matrix4d                       base_pose;
        std::shared_ptr<toppra::Parametrizer> trajectory;
        double                                start_time;
        double                                duration;
    };
    std::vector<Segment> segmented_trajectory;
};

}   // namespace on_orbit_planners
