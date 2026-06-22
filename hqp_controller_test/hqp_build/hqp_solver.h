#pragma once

#include <iostream>
#include <string>
#include <Eigen/Dense>
#include <proxsuite/proxqp/dense/dense.hpp>
#include <memory>

using namespace proxsuite::proxqp;

// 修改返回结构体，以返回两个QP的优化变量的最优解
struct HQPResult {
    Eigen::VectorXd q_ddot_task_optimal;    // 第一层QP的最优解 (x_optimal_l0)
    Eigen::VectorXd q_ddot_null_optimal;    // 第二层QP的最优解 (y_optimal)
    int overall_flag = 0;
    std::string overall_status;
    int level0_qp_status_flag = -1;
    int level1_qp_status_flag = -1;
    std::string level0_status;
    std::string level1_status;
    int level0_action_flag = 0;
    int level1_action_flag = 0;
    std::string level0_action_status;
    std::string level1_action_status;
    long long level0_iter = 0;
    long long level1_iter = 0;
    double level0_solve_time_us = 0.0;
    double level1_solve_time_us = 0.0;
    double total_qp_solve_time_us = 0.0;
    double level1_timeout_limit_us = 0.0;
    bool level0_solution_finite = false;
    bool level1_solution_finite = false;
    double level0_bound_violation = 0.0;
    double level1_zero_feasibility_violation = 0.0;
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

class HQPSolver {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    HQPSolver(int n_joints, double dt);

    int dof() const { return n_joints_; }

    HQPResult solve(
        const Eigen::VectorXd& q_current,
        const Eigen::VectorXd& v_current,
        const Eigen::MatrixXd& J,
        const Eigen::MatrixXd& J_dot,
        const Eigen::MatrixXd& M,
        const Eigen::MatrixXd& N,
        const Eigen::MatrixXd& Lambda_inv,
        const Eigen::VectorXd& f_r,
        const Eigen::VectorXd& acc_des_task,
        const Eigen::VectorXd& q_ddot_null_desired,
        const Eigen::VectorXd& q_min, const Eigen::VectorXd& q_max,
        const Eigen::VectorXd& v_min, const Eigen::VectorXd& v_max,
        const Eigen::VectorXd& tau_min, const Eigen::VectorXd& tau_max
    );

private:
    int n_joints_;
    double dt_;
    
    std::unique_ptr<dense::QP<double>> qp_l0_;
    std::unique_ptr<dense::QP<double>> qp_l1_;

    Eigen::MatrixXd H0_, C0_;
    Eigen::VectorXd g0_, l0_, u0_;

    Eigen::MatrixXd H1_, C1_level1; // 重命名以示区分
    Eigen::VectorXd g1_, l1_level1, u1_level1;
    
    Eigen::VectorXd target_l0_;
    HQPResult result_;
};
