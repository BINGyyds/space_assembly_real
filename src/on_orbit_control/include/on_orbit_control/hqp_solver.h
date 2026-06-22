#pragma once

#include <cstdint>
#include <iostream>
#include <memory>
#include <string>

#include <Eigen/Dense>
#include <proxsuite/proxqp/dense/dense.hpp>

using namespace proxsuite::proxqp;

struct HQPResult
{
    Eigen::VectorXd q_ddot_task_optimal;
    Eigen::VectorXd q_ddot_null_optimal;
    bool            solved = false;
    bool            solver_available = false;
    bool            using_fallback = false;
    int32_t         level0_status = -1;
    int32_t         level1_status = -1;
    int32_t         level0_qp_status_flag = -1;
    int32_t         level1_qp_status_flag = -1;
    int32_t         level0_action_flag = -1;
    int32_t         level1_action_flag = -1;
    int32_t         overall_flag = -1;
    std::string     level0_status_text;
    std::string     level1_status_text;
    std::string     level0_action_status;
    std::string     level1_action_status;
    std::string     overall_status;
    long long       level0_iter = 0;
    long long       level1_iter = 0;
    double          level0_solve_time_us = 0.0;
    double          level1_solve_time_us = 0.0;
    double          total_qp_solve_time_us = 0.0;
    double          level1_timeout_limit_us = 0.0;
    bool            level0_solution_finite = false;
    bool            level1_solution_finite = false;
    double          level0_bound_violation = 0.0;
    double          level1_zero_feasibility_violation = 0.0;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

class HQPSolver
{
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    HQPSolver(int n_joints, double dt);

    int dof() const { return n_joints_; }

    HQPResult solve(const Eigen::VectorXd& q_current,
                    const Eigen::VectorXd& v_current,
                    const Eigen::MatrixXd& J,
                    const Eigen::MatrixXd& J_dot,
                    const Eigen::MatrixXd& M,
                    const Eigen::MatrixXd& N,
                    const Eigen::MatrixXd& Lambda_inv,
                    const Eigen::VectorXd& f_r,
                    const Eigen::VectorXd& acc_des_task,
                    const Eigen::VectorXd& q_ddot_null_desired,
                    const Eigen::VectorXd& q_min,
                    const Eigen::VectorXd& q_max,
                    const Eigen::VectorXd& v_min,
                    const Eigen::VectorXd& v_max,
                    const Eigen::VectorXd& tau_min,
                    const Eigen::VectorXd& tau_max);

private:
    int    n_joints_;
    double dt_;

    std::unique_ptr<dense::QP<double>> qp_l0_;
    std::unique_ptr<dense::QP<double>> qp_l1_;

    Eigen::MatrixXd H0_;
    Eigen::MatrixXd C0_;
    Eigen::VectorXd g0_;
    Eigen::VectorXd l0_;
    Eigen::VectorXd u0_;

    Eigen::MatrixXd H1_;
    Eigen::MatrixXd C1_level1;
    Eigen::VectorXd g1_;
    Eigen::VectorXd l1_level1;
    Eigen::VectorXd u1_level1;

    Eigen::VectorXd target_l0_;
    HQPResult       result_;
};
