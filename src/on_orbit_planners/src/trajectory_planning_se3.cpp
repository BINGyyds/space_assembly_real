#include "on_orbit_planners/trajectory_planning_se3.h"
#include <iostream>
#include <pinocchio/spatial/explog.hpp>
#include <pinocchio/spatial/motion.hpp>
#include <pinocchio/spatial/se3.hpp>
#include <toppra/algorithm/toppra.hpp>
#include <toppra/constraint/linear_joint_acceleration.hpp>
#include <toppra/constraint/linear_joint_velocity.hpp>
#include <toppra/geometric_path/piecewise_poly_path.hpp>
#include <toppra/parametrizer/const_accel.hpp>

namespace on_orbit_planners {

TrajectoryPlannerSE3::TrajectoryPlannerSE3(const std::vector<Eigen::Vector3d>& position_waypoints,
                                           const std::vector<Eigen::Matrix3d>& orientation_waypoints,
                                           const std::vector<double>&          segment_v_max,
                                           const std::vector<double>&          segment_w_max,
                                           const std::vector<double>&          segment_a_max,
                                           const std::vector<double>&          segment_alpha_max)
    : segment_v_max_(segment_v_max)
    , segment_w_max_(segment_w_max)
    , segment_a_max_(segment_a_max)
    , segment_alpha_max_(segment_alpha_max)
    , total_duration(0.0)
{
    if (position_waypoints.size() != orientation_waypoints.size() || position_waypoints.size() < 2) {
        throw std::invalid_argument("Invalid waypoints");
    }

    const size_t num_segments = position_waypoints.size() - 1;
    if (segment_v_max_.size() != num_segments || segment_w_max_.size() != num_segments
        || segment_a_max_.size() != num_segments || segment_alpha_max_.size() != num_segments) {
        throw std::invalid_argument("Per-segment SE3 constraints must match the number of segments");
    }

    poses.reserve(position_waypoints.size());
    for (size_t i = 0; i < position_waypoints.size(); ++i) {
        Eigen::Matrix4d T   = Eigen::Matrix4d::Identity();
        T.block<3, 3>(0, 0) = orientation_waypoints[i];
        T.block<3, 1>(0, 3) = position_waypoints[i];
        poses.push_back(T);
    }
}

bool TrajectoryPlannerSE3::computeTrajectory()
{
    segmented_trajectory.clear();
    segment_durations_.clear();
    total_duration = 0.0;

    for (size_t i = 0; i < poses.size() - 1; ++i) {
        pinocchio::SE3 T_start(poses[i].block<3, 3>(0, 0), poses[i].block<3, 1>(0, 3));
        pinocchio::SE3 T_end(poses[i + 1].block<3, 3>(0, 0), poses[i + 1].block<3, 1>(0, 3));
        pinocchio::SE3 T_rel = T_start.inverse() * T_end;

        Eigen::Matrix<double, 6, 1> xi_f = pinocchio::log6(T_rel).toVector();

        toppra::Vectors positions(2);
        positions[0] = Eigen::VectorXd::Zero(6);
        positions[1] = xi_f;

        toppra::Vectors velocities(2);
        velocities[0] = Eigen::VectorXd::Zero(6);
        velocities[1] = Eigen::VectorXd::Zero(6);

        std::vector<double> times{0.0, 1.0};

        auto path = std::make_shared<toppra::PiecewisePolyPath>(
            toppra::PiecewisePolyPath::CubicHermiteSpline(positions, velocities, times));

        toppra::Vector vlim(6);
        vlim << segment_v_max_[i], segment_v_max_[i], segment_v_max_[i],
            segment_w_max_[i], segment_w_max_[i], segment_w_max_[i];
        auto vel_constraint = std::make_shared<toppra::constraint::LinearJointVelocity>(-vlim, vlim);

        toppra::Vector alim(6);
        alim << segment_a_max_[i], segment_a_max_[i], segment_a_max_[i],
            segment_alpha_max_[i], segment_alpha_max_[i], segment_alpha_max_[i];
        auto acc_constraint = std::make_shared<toppra::constraint::LinearJointAcceleration>(-alim, alim);

        toppra::algorithm::TOPPRA algo({vel_constraint, acc_constraint}, path);
        auto                      ret = algo.computePathParametrization(0, 0);
        if (ret != toppra::ReturnCode::OK) {
            std::cerr << "[SE3Planner] Segment " << i << " planning failed. Return code: " << (int)ret << std::endl;
            return false;
        }

        auto data = algo.getParameterizationData();
        auto traj = std::make_shared<toppra::parametrizer::ConstAccel>(path, data.gridpoints, data.parametrization);

        Segment seg;
        seg.base_pose  = poses[i];
        seg.trajectory = traj;
        seg.start_time = total_duration;
        auto interval  = traj->pathInterval();
        seg.duration   = interval[1] - interval[0];
        segmented_trajectory.push_back(seg);
        segment_durations_.push_back(seg.duration);
        total_duration += seg.duration;
    }
    return true;
}

TrajectoryPointState TrajectoryPlannerSE3::getState(double t) const
{
    t                         = std::max(0.0, std::min(t, total_duration));
    const Segment* target_seg = &segmented_trajectory.back();
    double         t_local    = target_seg->duration;

    for (const auto& seg : segmented_trajectory) {
        if (t >= seg.start_time && t <= seg.start_time + seg.duration) {
            target_seg = &seg;
            t_local    = t - seg.start_time;
            break;
        }
    }

    Eigen::VectorXd xi_rel      = target_seg->trajectory->eval_single(t_local, 0);
    Eigen::VectorXd xi_dot_rel  = target_seg->trajectory->eval_single(t_local, 1);
    Eigen::VectorXd xi_ddot_rel = target_seg->trajectory->eval_single(t_local, 2);

    pinocchio::SE3 T_rel = pinocchio::exp6(pinocchio::Motion(xi_rel));
    pinocchio::SE3 T_base(target_seg->base_pose.block<3, 3>(0, 0), target_seg->base_pose.block<3, 1>(0, 3));
    pinocchio::SE3 T_abs = T_base * T_rel;

    TrajectoryPointState state;
    state.has_pose = true;
    state.pos = T_abs.translation();
    Eigen::Quaterniond q(T_abs.rotation());
    if (q.w() < 0.0) {
        q.coeffs() *= -1.0;
    }
    state.quat << q.x(), q.y(), q.z(), q.w();

    pinocchio::Motion body_vel(xi_dot_rel);
    pinocchio::Motion spatial_vel = T_abs.act(body_vel);
    state.has_twist = true;
    state.vel                     = spatial_vel.linear();
    state.omega                   = spatial_vel.angular();

    pinocchio::Motion body_acc(xi_ddot_rel);
    pinocchio::Motion spatial_acc = T_abs.act(body_acc);
    state.has_acceleration = true;
    state.acc                     = spatial_acc.linear();
    state.alpha                   = spatial_acc.angular();

    state.has_body_twist = true;
    state.body_twist     = xi_dot_rel;
    state.has_body_acceleration = true;
    state.body_acc_twist = xi_ddot_rel;
    return state;
}

}   // namespace on_orbit_planners
