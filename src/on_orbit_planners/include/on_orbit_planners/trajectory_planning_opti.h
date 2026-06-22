#pragma once

#include <Eigen/Dense>
#include <memory>
#include <tuple>
#include <vector>

namespace on_orbit_planners {

struct TrajectoryPointState
{
    bool                        has_pose = true;
    Eigen::Vector3d             pos;
    Eigen::Vector3d             vel;
    Eigen::Vector3d             acc;
    Eigen::Vector4d             quat;   // x, y, z, w
    bool                        has_twist = false;
    Eigen::Vector3d             omega;
    bool                        has_acceleration = false;
    Eigen::Vector3d             alpha;
    bool                        has_body_twist = false;
    Eigen::Matrix<double, 6, 1> body_twist;
    bool                        has_body_acceleration = false;
    Eigen::Matrix<double, 6, 1> body_acc_twist;
};

class QuinticPolynomial
{
public:
    QuinticPolynomial(double p0, double pf, double v0, double vf, double a0, double af, double T);
    void evaluate(double t, double& p, double& v, double& a) const;

private:
    double coeffs[6];
    double coeffs_vel[5];
    double coeffs_acc[4];
};

class PositionTrajectory
{
public:
    PositionTrajectory(const std::vector<Eigen::Vector3d>& waypoints, const std::vector<double>& segment_durations);
    void   getState(double t, Eigen::Vector3d& pos, Eigen::Vector3d& vel, Eigen::Vector3d& acc) const;
    double getTotalDuration() const { return total_duration; }

private:
    int                            num_segments;
    double                         total_duration;
    std::vector<double>            segment_start_times;
    std::vector<QuinticPolynomial> segments_x;
    std::vector<QuinticPolynomial> segments_y;
    std::vector<QuinticPolynomial> segments_z;
};

class OrientationTrajectory
{
public:
    OrientationTrajectory(const std::vector<Eigen::Matrix3d>& waypoints, const std::vector<double>& segment_durations);
    void getState(double t, Eigen::Matrix3d& R, Eigen::Vector3d& omega_w, Eigen::Vector3d& alpha_w) const;
    void getQuaternionState(double t, Eigen::Vector4d& quat, Eigen::Vector3d& omega_w, Eigen::Vector3d& alpha_w) const;

private:
    int                          num_segments;
    double                       total_duration;
    std::vector<double>          segment_start_times;
    std::vector<Eigen::Matrix3d> rotation_waypoints;
    struct SegmentData
    {
        Eigen::Matrix3d   R_start;
        Eigen::Vector3d   axis;
        QuinticPolynomial magnitude_poly;
    };
    std::vector<SegmentData> segments_data;
};

class TrajectoryPlannerOpti
{
public:
    TrajectoryPlannerOpti(const std::vector<Eigen::Vector3d>& position_waypoints,
                          const std::vector<Eigen::Matrix3d>& orientation_waypoints,
                          const std::vector<double>&          segment_durations);

    TrajectoryPointState getState(double t) const;
    double               getTotalDuration() const { return total_duration; }

private:
    std::unique_ptr<PositionTrajectory>    pos_traj;
    std::unique_ptr<OrientationTrajectory> ori_traj;
    double                                 total_duration;
};

}   // namespace on_orbit_planners
