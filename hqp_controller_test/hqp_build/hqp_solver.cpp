#include "hqp_solver.h"
#include <chrono>
#include <iostream>
#include <cstdlib>
#include <cmath>

namespace {
constexpr bool kEnableLevel1QP = true;
constexpr bool kEnableLevel1TorqueConstraints = false;
constexpr double kLevel1SolveTimeoutUs = 200.0;
constexpr int kLevel1MaxIter = 20;
constexpr int kLevel1MaxIterIn = 10;

enum HQPActionFlag {
    HQP_ACTION_ACCEPTED = 0,
    HQP_ACTION_FALLBACK_BAD_STATUS = 1,
    HQP_ACTION_FALLBACK_NONFINITE = 2,
    HQP_ACTION_FALLBACK_TIMEOUT = 3,
    HQP_ACTION_DISABLED = 4,
};

int level0_constraint_count(const int n_joints) {
    return 3 * n_joints;
}

int level1_constraint_count(const int n_joints) {
    return (kEnableLevel1TorqueConstraints ? 3 : 2) * n_joints;
}

std::string qp_status_to_string(const QPSolverOutput status) {
    switch (status) {
        case QPSolverOutput::PROXQP_SOLVED:
            return "PROXQP_SOLVED";
        case QPSolverOutput::PROXQP_MAX_ITER_REACHED:
            return "PROXQP_MAX_ITER_REACHED";
        case QPSolverOutput::PROXQP_PRIMAL_INFEASIBLE:
            return "PROXQP_PRIMAL_INFEASIBLE";
        case QPSolverOutput::PROXQP_SOLVED_CLOSEST_PRIMAL_FEASIBLE:
            return "PROXQP_SOLVED_CLOSEST_PRIMAL_FEASIBLE";
        case QPSolverOutput::PROXQP_DUAL_INFEASIBLE:
            return "PROXQP_DUAL_INFEASIBLE";
        case QPSolverOutput::PROXQP_NOT_RUN:
            return "PROXQP_NOT_RUN";
        default:
            return "UNKNOWN_STATUS";
    }
}

int qp_status_to_flag(const QPSolverOutput status) {
    return static_cast<int>(status);
}

std::string action_flag_to_string(const int action_flag) {
    switch (action_flag) {
        case HQP_ACTION_ACCEPTED:
            return "ACCEPTED";
        case HQP_ACTION_FALLBACK_BAD_STATUS:
            return "FALLBACK_BAD_STATUS_TO_ZERO";
        case HQP_ACTION_FALLBACK_NONFINITE:
            return "FALLBACK_NONFINITE_TO_ZERO";
        case HQP_ACTION_FALLBACK_TIMEOUT:
            return "FALLBACK_TIMEOUT_TO_L0";
        case HQP_ACTION_DISABLED:
            return "DISABLED";
        default:
            return "UNKNOWN_ACTION";
    }
}

bool vector_is_finite(const Eigen::VectorXd& vector) {
    return vector.array().isFinite().all();
}

bool qp_status_is_acceptable(const QPSolverOutput status) {
    return status == QPSolverOutput::PROXQP_SOLVED ||
           status == QPSolverOutput::PROXQP_SOLVED_CLOSEST_PRIMAL_FEASIBLE;
}

double max_bound_violation(
    const Eigen::VectorXd& value,
    const Eigen::VectorXd& lower,
    const Eigen::VectorXd& upper
) {
    const Eigen::ArrayXd lower_violation = (lower.array() - value.array()).max(0.0);
    const Eigen::ArrayXd upper_violation = (value.array() - upper.array()).max(0.0);
    return std::max(lower_violation.maxCoeff(), upper_violation.maxCoeff());
}

double zero_feasibility_violation(
    const Eigen::VectorXd& lower,
    const Eigen::VectorXd& upper
) {
    const Eigen::ArrayXd lower_violation = lower.array().max(0.0);
    const Eigen::ArrayXd upper_violation = (-upper.array()).max(0.0);
    return std::max(lower_violation.maxCoeff(), upper_violation.maxCoeff());
}

double elapsed_us(
    const std::chrono::steady_clock::time_point& start,
    const std::chrono::steady_clock::time_point& end
) {
    return std::chrono::duration<double, std::micro>(end - start).count();
}
} // namespace

HQPSolver::HQPSolver(int n_joints, double dt) : n_joints_(n_joints), dt_(dt) {
    std::cout << "C++: Initializing HQPSolver for " << n_joints_ << " joints." << std::endl;

    const int n_in_level0 = level0_constraint_count(n_joints_);
    const int n_in_level1 = level1_constraint_count(n_joints_);

    // Level 0 QP
    qp_l0_ = std::make_unique<dense::QP<double>>(n_joints_, 0, n_in_level0);
    H0_.resize(n_joints_, n_joints_);
    g0_.resize(n_joints_);
    C0_.resize(n_in_level0, n_joints_);
    l0_.resize(n_in_level0);
    u0_.resize(n_in_level0);
    target_l0_.resize(6);

    // Level 1 QP
    qp_l1_ = std::make_unique<dense::QP<double>>(n_joints_, 0, n_in_level1);
    H1_.resize(n_joints_, n_joints_);
    g1_.resize(n_joints_);
    C1_level1.resize(n_in_level1, n_joints_);
    l1_level1.resize(n_in_level1);
    u1_level1.resize(n_in_level1);
}

HQPResult HQPSolver::solve(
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
) {
    const bool verbose = std::getenv("HQP_DEBUG") != nullptr;
    const double level1_constraint_relaxation = 1e-6;

    const int n_in_level0 = level0_constraint_count(n_joints_);
    const int n_in_level1 = level1_constraint_count(n_joints_);

    // Re-create QP instances every call so an infeasible previous solve cannot
    // poison the internal state of the next iteration.
    qp_l0_ = std::make_unique<dense::QP<double>>(n_joints_, 0, n_in_level0);
    qp_l1_ = std::make_unique<dense::QP<double>>(n_joints_, 0, n_in_level1);
    qp_l0_->settings.compute_timings = true;
    qp_l1_->settings.compute_timings = true;
    qp_l1_->settings.max_iter = kLevel1MaxIter;
    qp_l1_->settings.max_iter_in = kLevel1MaxIterIn;
    C0_.resize(n_in_level0, n_joints_);
    C0_.setZero();
    l0_.resize(n_in_level0);
    l0_.setZero();
    u0_.resize(n_in_level0);
    u0_.setZero();
    C1_level1.resize(n_in_level1, n_joints_);
    C1_level1.setZero();
    l1_level1.resize(n_in_level1);
    l1_level1.setZero();
    u1_level1.resize(n_in_level1);
    u1_level1.setZero();

    if (verbose) {
        std::cout << "[HQP] solve start" << std::endl;
    }

    result_.level1_timeout_limit_us = kLevel1SolveTimeoutUs;

    // -----------------------------------------------------------------
    // --- STAGE 1: Solve Level 0 QP for Task Acceleration -----------
    // -----------------------------------------------------------------
    if (verbose) {
        std::cout << "[HQP] building level 0 QP" << std::endl;
    }
    
    // 1. Build Objective: H0 and g0
    target_l0_ = acc_des_task + Lambda_inv * f_r - J_dot * v_current;
    H0_ = J.transpose() * J;
    g0_ = -J.transpose() * target_l0_;
    H0_.diagonal().array() += 1e-9;

    // 2. Build Constraints: C0, l0, u0 (for the variable x)
    const double dt_x3 = 3.0 * dt_;
    const double dt_sq_x9 = 9.0 * dt_ * dt_;

    // Velocity constraints: v_min <= v_curr + dt*3*x <= v_max
    C0_.block(0, 0, n_joints_, n_joints_).setIdentity();
    u0_.segment(0, n_joints_) = (v_max - v_current) / dt_x3;
    l0_.segment(0, n_joints_) = (v_min - v_current) / dt_x3;

    // Position constraints: q_min <= q_curr + dt*3*v_curr + dt^2*9*x <= q_max
    C0_.block(n_joints_, 0, n_joints_, n_joints_).setIdentity();
    u0_.segment(n_joints_, n_joints_) = (q_max - q_current - v_current * dt_x3) / dt_sq_x9;
    l0_.segment(n_joints_, n_joints_) = (q_min - q_current - v_current * dt_x3) / dt_sq_x9;

    // Torque constraints: tau_min <= M*x <= tau_max
    C0_.block(2 * n_joints_, 0, n_joints_, n_joints_) = M;
    u0_.segment(2 * n_joints_, n_joints_) = tau_max;
    l0_.segment(2 * n_joints_, n_joints_) = tau_min;

    // 3. Solve QP0
    if (verbose) {
        std::cout << "[HQP] solving level 0 QP" << std::endl;
    }
    qp_l0_->init(H0_, g0_, Eigen::MatrixXd(), Eigen::VectorXd(), C0_, l0_, u0_);
    const auto level0_start = std::chrono::steady_clock::now();
    qp_l0_->solve();
    const auto level0_end = std::chrono::steady_clock::now();
    
    // Store optimal task acceleration (x_optimal_l0)
    result_.q_ddot_task_optimal = qp_l0_->results.x;
    result_.level0_qp_status_flag = qp_status_to_flag(qp_l0_->results.info.status);
    result_.level0_status = qp_status_to_string(qp_l0_->results.info.status);
    result_.level0_iter = static_cast<long long>(qp_l0_->results.info.iter);
    result_.level0_solve_time_us = elapsed_us(level0_start, level0_end);
    result_.level0_solution_finite = vector_is_finite(result_.q_ddot_task_optimal);
    result_.level0_bound_violation = max_bound_violation(C0_ * result_.q_ddot_task_optimal, l0_, u0_);

    result_.level0_action_flag = HQP_ACTION_ACCEPTED;
    if (!result_.level0_solution_finite) {
        result_.level0_action_flag = HQP_ACTION_FALLBACK_NONFINITE;
        result_.q_ddot_task_optimal.setZero(n_joints_);
        result_.level0_solution_finite = true;
    } else if (!qp_status_is_acceptable(qp_l0_->results.info.status)) {
        result_.level0_action_flag = HQP_ACTION_FALLBACK_BAD_STATUS;
        result_.q_ddot_task_optimal.setZero(n_joints_);
    }
    result_.level0_action_status = action_flag_to_string(result_.level0_action_flag);

    // -----------------------------------------------------------------
    // --- STAGE 2: Solve Level 1 QP for Null-space Acceleration -----
    // -----------------------------------------------------------------
    if constexpr (kEnableLevel1QP) {
        if (verbose) {
            std::cout << "[HQP] building level 1 QP" << std::endl;
        }
        // This part is now rewritten to match your Python logic precisely.

        const Eigen::VectorXd& x_task_opt = result_.q_ddot_task_optimal;

        // 1. Build Objective: H1 and g1 (for variable y)
        // min || y - y_des ||^2  => 0.5 * y.T * (2*I) * y + (-2*y_des).T * y
        H1_.setIdentity();
        g1_ = -q_ddot_null_desired;

        // 2. Build Constraints (on x_final = x_task_opt + N @ y)
        C1_level1.block(0, 0, n_joints_, n_joints_) = N;
        l1_level1.segment(0, n_joints_) =
            l0_.segment(0, n_joints_) - x_task_opt.array().matrix()
            - Eigen::VectorXd::Constant(n_joints_, level1_constraint_relaxation);
        u1_level1.segment(0, n_joints_) =
            u0_.segment(0, n_joints_) - x_task_opt.array().matrix()
            + Eigen::VectorXd::Constant(n_joints_, level1_constraint_relaxation);

        C1_level1.block(n_joints_, 0, n_joints_, n_joints_) = N;
        l1_level1.segment(n_joints_, n_joints_) =
            l0_.segment(n_joints_, n_joints_) - x_task_opt.array().matrix()
            - Eigen::VectorXd::Constant(n_joints_, level1_constraint_relaxation);
        u1_level1.segment(n_joints_, n_joints_) =
            u0_.segment(n_joints_, n_joints_) - x_task_opt.array().matrix()
            + Eigen::VectorXd::Constant(n_joints_, level1_constraint_relaxation);

        if constexpr (kEnableLevel1TorqueConstraints) {
            // Torque constraints
            C1_level1.block(2 * n_joints_, 0, n_joints_, n_joints_) = M * N;
            l1_level1.segment(2 * n_joints_, n_joints_) =
                tau_min - M * x_task_opt - Eigen::VectorXd::Constant(n_joints_, level1_constraint_relaxation);
            u1_level1.segment(2 * n_joints_, n_joints_) =
                tau_max - M * x_task_opt + Eigen::VectorXd::Constant(n_joints_, level1_constraint_relaxation);
        }

        result_.level1_zero_feasibility_violation = zero_feasibility_violation(l1_level1, u1_level1);

        // 3. Solve QP1
        if (verbose) {
            std::cout << "[HQP] solving level 1 QP" << std::endl;
        }
        qp_l1_->init(H1_, g1_, Eigen::MatrixXd(), Eigen::VectorXd(), C1_level1, l1_level1, u1_level1);
        const auto level1_start = std::chrono::steady_clock::now();
        qp_l1_->solve();
        const auto level1_end = std::chrono::steady_clock::now();

        result_.q_ddot_null_optimal = qp_l1_->results.x;
        result_.level1_qp_status_flag = qp_status_to_flag(qp_l1_->results.info.status);
        result_.level1_status = qp_status_to_string(qp_l1_->results.info.status);
        result_.level1_iter = static_cast<long long>(qp_l1_->results.info.iter);
        result_.level1_solve_time_us = elapsed_us(level1_start, level1_end);
        result_.level1_solution_finite = vector_is_finite(result_.q_ddot_null_optimal);

        result_.level1_action_flag = HQP_ACTION_ACCEPTED;
        if (result_.level1_solve_time_us > kLevel1SolveTimeoutUs) {
            result_.level1_action_flag = HQP_ACTION_FALLBACK_TIMEOUT;
            result_.q_ddot_null_optimal.setZero(n_joints_);
            result_.level1_solution_finite = true;
        } else if (!result_.level1_solution_finite) {
            result_.level1_action_flag = HQP_ACTION_FALLBACK_NONFINITE;
            result_.q_ddot_null_optimal.setZero(n_joints_);
            result_.level1_solution_finite = true;
        } else if (!qp_status_is_acceptable(qp_l1_->results.info.status)) {
            result_.level1_action_flag = HQP_ACTION_FALLBACK_BAD_STATUS;
            result_.q_ddot_null_optimal.setZero(n_joints_);
        }
        result_.level1_action_status = action_flag_to_string(result_.level1_action_flag);
    } else {
        result_.q_ddot_null_optimal = Eigen::VectorXd::Zero(n_joints_);
        result_.level1_qp_status_flag = qp_status_to_flag(QPSolverOutput::PROXQP_NOT_RUN);
        result_.level1_status = qp_status_to_string(QPSolverOutput::PROXQP_NOT_RUN);
        result_.level1_action_flag = HQP_ACTION_DISABLED;
        result_.level1_action_status = action_flag_to_string(result_.level1_action_flag);
        result_.level1_iter = 0;
        result_.level1_solve_time_us = 0.0;
        result_.level1_solution_finite = true;
        result_.level1_zero_feasibility_violation = 0.0;
    }

    const bool level0_ok = result_.level0_action_flag == HQP_ACTION_ACCEPTED;
    if constexpr (kEnableLevel1QP) {
        switch (result_.level1_action_flag) {
            case HQP_ACTION_ACCEPTED:
                result_.overall_flag = level0_ok ? 0 : 1;
                result_.overall_status = level0_ok ? "OK" : "L0_DEGRADED";
                break;
            case HQP_ACTION_FALLBACK_TIMEOUT:
                result_.overall_flag = level0_ok ? 2 : 3;
                result_.overall_status = level0_ok
                    ? "L1_TIMEOUT_FALLBACK_L0"
                    : "L0_DEGRADED_L1_TIMEOUT_FALLBACK_L0";
                break;
            case HQP_ACTION_FALLBACK_NONFINITE:
                result_.overall_flag = level0_ok ? 2 : 3;
                result_.overall_status = level0_ok
                    ? "L1_NONFINITE_FALLBACK_L0"
                    : "L0_DEGRADED_L1_NONFINITE_FALLBACK_L0";
                break;
            default:
                result_.overall_flag = level0_ok ? 2 : 3;
                result_.overall_status = level0_ok
                    ? "L1_STATUS_FALLBACK_L0"
                    : "L0_DEGRADED_L1_STATUS_FALLBACK_L0";
                break;
        }
    } else {
        result_.overall_flag = level0_ok ? 4 : 5;
        result_.overall_status = level0_ok ? "L1_DISABLED" : "L0_DEGRADED_L1_DISABLED";
    }
    result_.total_qp_solve_time_us = result_.level0_solve_time_us + result_.level1_solve_time_us;

    if (verbose) {
        std::cout << "[HQP] solve done" << std::endl;
    }

    return result_;
}
