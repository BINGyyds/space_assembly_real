#include "on_orbit_planners/trajectory_planning_opti.h"
#include <algorithm>
#include <iostream>
#include <memory>
#include <pinocchio/spatial/explog.hpp>
#include <pinocchio/spatial/se3.hpp>

namespace on_orbit_planners {

// QuinticPolynomial
QuinticPolynomial::QuinticPolynomial(double p0, double pf, double v0, double vf, double a0, double af, double T)
{
    double                      T2 = T * T, T3 = T2 * T, T4 = T3 * T, T5 = T4 * T;
    Eigen::Matrix<double, 6, 6> A;
    A << T5, T4, T3, T2, T, 1, 5 * T4, 4 * T3, 3 * T2, 2 * T, 1, 0, 20 * T3, 12 * T2, 6 * T, 2, 0, 0, 0, 0, 0, 0, 0, 1,
        0, 0, 0, 0, 1, 0, 0, 0, 0, 2, 0, 0;
    Eigen::Matrix<double, 6, 1> b;
    b << pf, vf, af, p0, v0, a0;
    Eigen::Matrix<double, 6, 1> x = A.colPivHouseholderQr().solve(b);
    for (int i = 0; i < 6; ++i)
        coeffs[i] = x(i);

    coeffs_vel[0] = 5 * coeffs[0];
    coeffs_vel[1] = 4 * coeffs[1];
    coeffs_vel[2] = 3 * coeffs[2];
    coeffs_vel[3] = 2 * coeffs[3];
    coeffs_vel[4] = coeffs[4];

    coeffs_acc[0] = 20 * coeffs[0];
    coeffs_acc[1] = 12 * coeffs[1];
    coeffs_acc[2] = 6 * coeffs[2];
    coeffs_acc[3] = 2 * coeffs[3];
}

void QuinticPolynomial::evaluate(double t, double& p, double& v, double& a) const
{
    p = coeffs[0];
    for (int i = 1; i < 6; ++i)
        p = p * t + coeffs[i];
    v = coeffs_vel[0];
    for (int i = 1; i < 5; ++i)
        v = v * t + coeffs_vel[i];
    a = coeffs_acc[0];
    for (int i = 1; i < 4; ++i)
        a = a * t + coeffs_acc[i];
}

// PositionTrajectory
PositionTrajectory::PositionTrajectory(const std::vector<Eigen::Vector3d>& waypoints,
                                       const std::vector<double>&          segment_durations)
{
    num_segments   = segment_durations.size();
    total_duration = 0.0;
    segment_start_times.resize(num_segments);
    for (int i = 0; i < num_segments; ++i) {
        segment_start_times[i] = total_duration;
        total_duration += segment_durations[i];
    }

    double v_prev[3] = {0, 0, 0}, a_prev[3] = {0, 0, 0};
    for (int i = 0; i < num_segments; ++i) {
        double duration = segment_durations[i];

        QuinticPolynomial px(waypoints[i].x(), waypoints[i + 1].x(), v_prev[0], 0, a_prev[0], 0, duration);
        QuinticPolynomial py(waypoints[i].y(), waypoints[i + 1].y(), v_prev[1], 0, a_prev[1], 0, duration);
        QuinticPolynomial pz(waypoints[i].z(), waypoints[i + 1].z(), v_prev[2], 0, a_prev[2], 0, duration);

        segments_x.push_back(px);
        segments_y.push_back(py);
        segments_z.push_back(pz);

        double p;
        px.evaluate(duration, p, v_prev[0], a_prev[0]);
        py.evaluate(duration, p, v_prev[1], a_prev[1]);
        pz.evaluate(duration, p, v_prev[2], a_prev[2]);
    }
}

void PositionTrajectory::getState(double t, Eigen::Vector3d& pos, Eigen::Vector3d& vel, Eigen::Vector3d& acc) const
{
    t = std::max(0.0, std::min(t, total_duration));
    int idx =
        std::upper_bound(segment_start_times.begin(), segment_start_times.end(), t) - segment_start_times.begin() - 1;
    idx            = std::max(0, std::min(idx, num_segments - 1));
    double local_t = t - segment_start_times[idx];

    segments_x[idx].evaluate(local_t, pos.x(), vel.x(), acc.x());
    segments_y[idx].evaluate(local_t, pos.y(), vel.y(), acc.y());
    segments_z[idx].evaluate(local_t, pos.z(), vel.z(), acc.z());
}

// OrientationTrajectory
OrientationTrajectory::OrientationTrajectory(const std::vector<Eigen::Matrix3d>& waypoints,
                                             const std::vector<double>&          segment_durations)
{
    num_segments   = segment_durations.size();
    total_duration = 0.0;
    segment_start_times.resize(num_segments);
    for (int i = 0; i < num_segments; ++i) {
        segment_start_times[i] = total_duration;
        total_duration += segment_durations[i];
    }
    rotation_waypoints = waypoints;

    double          v_prev = 0.0, a_prev = 0.0;
    Eigen::Vector3d prev_axis = Eigen::Vector3d::Zero();

    for (int i = 0; i < num_segments; ++i) {
        Eigen::Matrix3d R_start  = rotation_waypoints[i];
        Eigen::Matrix3d R_end    = rotation_waypoints[i + 1];
        double          duration = segment_durations[i];

        Eigen::Matrix3d R_rel     = R_start.transpose() * R_end;
        Eigen::Vector3d omega_vec = pinocchio::log3(R_rel);
        double          magnitude = omega_vec.norm();
        Eigen::Vector3d axis;
        if (magnitude < 1e-10) {
            axis = Eigen::Vector3d::Zero();
        }
        else {
            axis = omega_vec / magnitude;
        }

        double v0 = 0.0, a0 = 0.0;
        if (i > 0 && v_prev != 0.0) {
            double prev_norm = prev_axis.norm();
            double cur_norm  = axis.norm();
            if (prev_norm > 1e-9 && cur_norm > 1e-9) {
                double dot = prev_axis.dot(axis);
                if (std::abs(dot) > 0.5) {
                    v0 = v_prev * dot;
                    if (a_prev != 0.0)
                        a0 = a_prev * dot;
                }
            }
        }

        QuinticPolynomial magnitude_poly(0.0, magnitude, v0, 0.0, a0, 0.0, duration);
        segments_data.push_back({R_start, axis, magnitude_poly});

        double p;
        magnitude_poly.evaluate(duration, p, v_prev, a_prev);
        prev_axis = axis;
    }
}

void OrientationTrajectory::getState(double t, Eigen::Matrix3d& R, Eigen::Vector3d& omega_w,
                                     Eigen::Vector3d& alpha_w) const
{
    t = std::max(0.0, std::min(t, total_duration));
    int idx =
        std::upper_bound(segment_start_times.begin(), segment_start_times.end(), t) - segment_start_times.begin() - 1;
    idx            = std::max(0, std::min(idx, num_segments - 1));
    double local_t = t - segment_start_times[idx];

    const auto& seg = segments_data[idx];
    double      theta, theta_dot, theta_ddot;
    seg.magnitude_poly.evaluate(local_t, theta, theta_dot, theta_ddot);

    Eigen::Vector3d omega_b = seg.axis * theta_dot;
    Eigen::Vector3d alpha_b = seg.axis * theta_ddot;

    if (std::abs(theta) < 1e-10) {
        R = seg.R_start;
    }
    else {
        R = seg.R_start * pinocchio::exp3(theta * seg.axis);
    }
    // Express the body-axis derivatives in the current world frame. For this
    // single-axis interpolation this is equivalent to seg.R_start * (...), but
    // writing it with R makes the frame conversion explicit at the call site.
    omega_w = R * omega_b;
    alpha_w = R * alpha_b;
}

void OrientationTrajectory::getQuaternionState(double t, Eigen::Vector4d& quat, Eigen::Vector3d& omega_w,
                                               Eigen::Vector3d& alpha_w) const
{
    Eigen::Matrix3d R;
    getState(t, R, omega_w, alpha_w);
    Eigen::Quaterniond q(R);
    if (q.w() < 0.0) {
        q.coeffs() *= -1.0;
    }
    quat << q.x(), q.y(), q.z(), q.w();
}

// TrajectoryPlannerOpti
TrajectoryPlannerOpti::TrajectoryPlannerOpti(const std::vector<Eigen::Vector3d>& position_waypoints,
                                             const std::vector<Eigen::Matrix3d>& orientation_waypoints,
                                             const std::vector<double>&          segment_durations)
{
    pos_traj       = std::make_unique<PositionTrajectory>(position_waypoints, segment_durations);
    ori_traj       = std::make_unique<OrientationTrajectory>(orientation_waypoints, segment_durations);
    total_duration = pos_traj->getTotalDuration();
}

TrajectoryPointState TrajectoryPlannerOpti::getState(double t) const
{
    TrajectoryPointState state;
    pos_traj->getState(t, state.pos, state.vel, state.acc);
    ori_traj->getQuaternionState(t, state.quat, state.omega, state.alpha);
    state.has_pose = true;
    state.has_twist = false;
    state.has_acceleration = false;
    state.has_body_twist = false;
    state.body_twist.setZero();
    state.has_body_acceleration = false;
    state.body_acc_twist.setZero();
    return state;
}

}   // namespace on_orbit_planners
