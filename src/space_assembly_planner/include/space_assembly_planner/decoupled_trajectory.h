#pragma once

#include <vector>

#include <Eigen/Core>

#include "space_assembly_common/lie_group.h"

namespace space_assembly_planner {

struct DecoupledTrajectorySample {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    space_assembly_common::lie_group::Vector6d spatial_twist =
        space_assembly_common::lie_group::Vector6d::Zero();
    space_assembly_common::lie_group::Vector6d spatial_acceleration =
        space_assembly_common::lie_group::Vector6d::Zero();
    bool finished = false;
};

class DecoupledTrajectory {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    using TransformVector = std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>;

    DecoupledTrajectory(const TransformVector& waypoints, const std::vector<double>& segment_durations);

    double duration() const;

    DecoupledTrajectorySample sample(double time) const;

private:
    struct Segment {
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW

        Eigen::Matrix4d start = Eigen::Matrix4d::Identity();
        Eigen::Matrix4d goal = Eigen::Matrix4d::Identity();
        Eigen::Vector3d position_delta = Eigen::Vector3d::Zero();
        Eigen::Vector3d rotation_axis = Eigen::Vector3d::UnitX();
        double rotation_angle = 0.0;
        double duration = 0.0;
        double start_time = 0.0;
    };

    using SegmentVector = std::vector<Segment, Eigen::aligned_allocator<Segment>>;

    SegmentVector segments_;
    double total_duration_ = 0.0;
};

} // namespace space_assembly_planner
