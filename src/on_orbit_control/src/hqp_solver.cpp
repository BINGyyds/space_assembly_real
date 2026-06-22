#include "on_orbit_control/hqp_solver.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>

namespace {

constexpr bool   kEnableConstraints             = true;
constexpr bool   kEnableTorqueConstraints       = false;
constexpr bool   kEnableLevel0ClosedFormSolve   = false;
constexpr bool   kEnableLevel1QP                = false;
constexpr bool   kEnableLevel0Constraints       = kEnableConstraints;
constexpr bool   kEnableLevel1Constraints       = kEnableConstraints;
constexpr bool   kEnableLevel0TorqueConstraints =
    kEnableLevel0Constraints && kEnableTorqueConstraints;
constexpr bool   kEnableLevel1TorqueConstraints =
    kEnableLevel1Constraints && kEnableTorqueConstraints;
constexpr double  kLevel1SolveTimeoutUs         = 100.0;
constexpr int     kLevel1MaxIter                = 200;
constexpr int     kLevel1MaxIterIn              = 100;
constexpr int32_t kClosedFormSolvedFlag         = -100;

enum HQPActionFlag : int32_t
{
    HQP_ACTION_ACCEPTED            = 0,
    HQP_ACTION_FALLBACK_BAD_STATUS = 1,
    HQP_ACTION_FALLBACK_NONFINITE  = 2,
    HQP_ACTION_FALLBACK_TIMEOUT    = 3,
    HQP_ACTION_DISABLED            = 4,
    HQP_ACTION_SKIPPED_UPSTREAM_FAILURE = 5,
};

enum HQPSolveStatus : int32_t
{
    HQP_SOLVE_OK                                 = 0,
    HQP_SOLVE_L0_DEGRADED                        = 1,
    HQP_SOLVE_L1_TIMEOUT_FALLBACK_L0             = 2,
    HQP_SOLVE_L0_DEGRADED_L1_TIMEOUT_FALLBACK_L0 = 3,
    HQP_SOLVE_L1_NONFINITE_FALLBACK_L0           = 4,
    HQP_SOLVE_L0_DEGRADED_L1_NONFINITE_FALLBACK_L0 = 5,
    HQP_SOLVE_L1_STATUS_FALLBACK_L0              = 6,
    HQP_SOLVE_L0_DEGRADED_L1_STATUS_FALLBACK_L0  = 7,
    HQP_SOLVE_L1_DISABLED                        = 8,
    HQP_SOLVE_L0_DEGRADED_L1_DISABLED            = 9,
};

int level0ConstraintCount(const int n_joints)
{
    if constexpr (!kEnableLevel0Constraints) {
        return 0;
    }
    return (kEnableLevel0TorqueConstraints ? 3 : 2) * n_joints;
}

int level1ConstraintCount(const int n_joints)
{
    if constexpr (!kEnableLevel1Constraints) {
        return 0;
    }
    return (kEnableLevel1TorqueConstraints ? 3 : 2) * n_joints;
}

std::string qpStatusToString(const QPSolverOutput status)
{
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

int32_t qpStatusToFlag(const QPSolverOutput status)
{
    return static_cast<int32_t>(status);
}

std::string actionFlagToString(const int32_t action_flag)
{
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
        case HQP_ACTION_SKIPPED_UPSTREAM_FAILURE:
            return "SKIPPED_DUE_TO_L0_DEGRADED";
        default:
            return "UNKNOWN_ACTION";
    }
}

std::string solveStatusToString(const HQPSolveStatus status)
{
    switch (status) {
        case HQP_SOLVE_OK:
            return "OK";
        case HQP_SOLVE_L0_DEGRADED:
            return "L0_DEGRADED";
        case HQP_SOLVE_L1_TIMEOUT_FALLBACK_L0:
            return "L1_TIMEOUT_FALLBACK_L0";
        case HQP_SOLVE_L0_DEGRADED_L1_TIMEOUT_FALLBACK_L0:
            return "L0_DEGRADED_L1_TIMEOUT_FALLBACK_L0";
        case HQP_SOLVE_L1_NONFINITE_FALLBACK_L0:
            return "L1_NONFINITE_FALLBACK_L0";
        case HQP_SOLVE_L0_DEGRADED_L1_NONFINITE_FALLBACK_L0:
            return "L0_DEGRADED_L1_NONFINITE_FALLBACK_L0";
        case HQP_SOLVE_L1_STATUS_FALLBACK_L0:
            return "L1_STATUS_FALLBACK_L0";
        case HQP_SOLVE_L0_DEGRADED_L1_STATUS_FALLBACK_L0:
            return "L0_DEGRADED_L1_STATUS_FALLBACK_L0";
        case HQP_SOLVE_L1_DISABLED:
            return "L1_DISABLED";
        case HQP_SOLVE_L0_DEGRADED_L1_DISABLED:
            return "L0_DEGRADED_L1_DISABLED";
        default:
            return "UNKNOWN_SOLVE_STATUS";
    }
}

bool vectorIsFinite(const Eigen::VectorXd& vector)
{
    return vector.array().isFinite().all();
}

bool dtIsValid(const double dt)
{
    return std::isfinite(dt) && dt > 0.0;
}

bool solveClosedForm(const Eigen::MatrixXd& H,
                     const Eigen::VectorXd& g,
                     Eigen::VectorXd*       solution)
{
    if (solution == nullptr) {
        return false;
    }

    Eigen::LDLT<Eigen::MatrixXd> ldlt(H);
    if (ldlt.info() != Eigen::Success) {
        return false;
    }

    *solution = ldlt.solve(-g);
    return ldlt.info() == Eigen::Success && vectorIsFinite(*solution);
}

bool qpStatusIsAcceptable(const QPSolverOutput status)
{
    return status == QPSolverOutput::PROXQP_SOLVED ||
           status == QPSolverOutput::PROXQP_SOLVED_CLOSEST_PRIMAL_FEASIBLE;
}

double maxBoundViolation(const Eigen::VectorXd& value,
                         const Eigen::VectorXd& lower,
                         const Eigen::VectorXd& upper)
{
    if (value.size() == 0 || lower.size() == 0 || upper.size() == 0) {
        return 0.0;
    }

    const Eigen::ArrayXd lower_violation = (lower.array() - value.array()).max(0.0);
    const Eigen::ArrayXd upper_violation = (value.array() - upper.array()).max(0.0);
    return std::max(lower_violation.maxCoeff(), upper_violation.maxCoeff());
}

double zeroFeasibilityViolation(const Eigen::VectorXd& lower,
                                const Eigen::VectorXd& upper)
{
    if (lower.size() == 0 || upper.size() == 0) {
        return 0.0;
    }

    const Eigen::ArrayXd lower_violation = lower.array().max(0.0);
    const Eigen::ArrayXd upper_violation = (-upper.array()).max(0.0);
    return std::max(lower_violation.maxCoeff(), upper_violation.maxCoeff());
}

double elapsedUs(const std::chrono::steady_clock::time_point& start,
                 const std::chrono::steady_clock::time_point& end)
{
    return std::chrono::duration<double, std::micro>(end - start).count();
}

}   // namespace

HQPSolver::HQPSolver(int n_joints, double dt)
    : n_joints_(n_joints)
    , dt_(dt)
{
    std::cout << "C++: Initializing HQPSolver for " << n_joints_ << " joints." << std::endl;

    const int n_in_level0 = level0ConstraintCount(n_joints_);
    const int n_in_level1 = level1ConstraintCount(n_joints_);

    qp_l0_ = std::make_unique<dense::QP<double>>(n_joints_, 0, n_in_level0);
    H0_.resize(n_joints_, n_joints_);
    g0_.resize(n_joints_);
    C0_.resize(n_in_level0, n_joints_);
    l0_.resize(n_in_level0);
    u0_.resize(n_in_level0);
    target_l0_.resize(6);

    qp_l1_ = std::make_unique<dense::QP<double>>(n_joints_, 0, n_in_level1);
    H1_.resize(n_joints_, n_joints_);
    g1_.resize(n_joints_);
    C1_level1.resize(n_in_level1, n_joints_);
    l1_level1.resize(n_in_level1);
    u1_level1.resize(n_in_level1);
}

HQPResult HQPSolver::solve(const Eigen::VectorXd& q_current,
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
                           const Eigen::VectorXd& tau_max)
{
    const bool   verbose                      = std::getenv("HQP_DEBUG") != nullptr;
    const double level1_constraint_relaxation = 1e-6;
    const int    n_in_level0                  = level0ConstraintCount(n_joints_);
    const int    n_in_level1                  = level1ConstraintCount(n_joints_);

    result_                         = HQPResult{};
    result_.solver_available        = true;
    result_.using_fallback          = true;
    result_.level1_timeout_limit_us = kLevel1SolveTimeoutUs;
    result_.q_ddot_task_optimal     = Eigen::VectorXd::Zero(n_joints_);
    result_.q_ddot_null_optimal     = Eigen::VectorXd::Zero(n_joints_);
    result_.level0_status           = qpStatusToFlag(QPSolverOutput::PROXQP_NOT_RUN);
    result_.level1_status           = qpStatusToFlag(QPSolverOutput::PROXQP_NOT_RUN);
    result_.level0_qp_status_flag   = result_.level0_status;
    result_.level1_qp_status_flag   = result_.level1_status;
    result_.level0_status_text      = qpStatusToString(QPSolverOutput::PROXQP_NOT_RUN);
    result_.level1_status_text      = qpStatusToString(QPSolverOutput::PROXQP_NOT_RUN);

    // Reuse preallocated solver instances to avoid per-cycle heap churn in the control loop.
    if (!qp_l0_) {
        qp_l0_ = std::make_unique<dense::QP<double>>(n_joints_, 0, n_in_level0);
    }
    if (!qp_l1_) {
        qp_l1_ = std::make_unique<dense::QP<double>>(n_joints_, 0, n_in_level1);
    }
    qp_l0_->settings.compute_timings = true;
    qp_l1_->settings.compute_timings = true;
    qp_l1_->settings.max_iter        = kLevel1MaxIter;
    qp_l1_->settings.max_iter_in     = kLevel1MaxIterIn;

    if (C0_.rows() != n_in_level0 || C0_.cols() != n_joints_) {
        C0_.resize(n_in_level0, n_joints_);
    }
    C0_.setZero();
    if (l0_.size() != n_in_level0) {
        l0_.resize(n_in_level0);
    }
    l0_.setZero();
    if (u0_.size() != n_in_level0) {
        u0_.resize(n_in_level0);
    }
    u0_.setZero();

    if (C1_level1.rows() != n_in_level1 || C1_level1.cols() != n_joints_) {
        C1_level1.resize(n_in_level1, n_joints_);
    }
    C1_level1.setZero();
    if (l1_level1.size() != n_in_level1) {
        l1_level1.resize(n_in_level1);
    }
    l1_level1.setZero();
    if (u1_level1.size() != n_in_level1) {
        u1_level1.resize(n_in_level1);
    }
    u1_level1.setZero();

    if (verbose) {
        std::cout << "[HQP] solve start" << std::endl;
    }

    if (verbose) {
        std::cout << "[HQP] building level 0 QP" << std::endl;
    }

    if constexpr (kEnableLevel0Constraints) {
        if (!dtIsValid(dt_)) {
            result_.level0_status_text     = "INVALID_DT";
            result_.level0_action_flag     = HQP_ACTION_FALLBACK_BAD_STATUS;
            result_.level0_action_status   = "INVALID_DT";
            result_.level0_solution_finite = true;

            result_.level1_status                     = qpStatusToFlag(QPSolverOutput::PROXQP_NOT_RUN);
            result_.level1_qp_status_flag             = result_.level1_status;
            result_.level1_status_text                = qpStatusToString(QPSolverOutput::PROXQP_NOT_RUN);
            result_.level1_action_flag                = HQP_ACTION_SKIPPED_UPSTREAM_FAILURE;
            result_.level1_action_status              = actionFlagToString(result_.level1_action_flag);
            result_.level1_solution_finite            = true;
            result_.level1_zero_feasibility_violation = 0.0;

            result_.overall_flag   = static_cast<int32_t>(HQP_SOLVE_L0_DEGRADED);
            result_.overall_status = solveStatusToString(HQP_SOLVE_L0_DEGRADED);
            result_.solved         = false;
            result_.using_fallback = true;

            if (verbose) {
                std::cout << "[HQP] invalid dt for constrained solve: dt=" << dt_ << std::endl;
            }
            return result_;
        }
    }

    // Level 0: task acceleration solve with optional velocity / position / torque bounds.
    target_l0_ = acc_des_task + Lambda_inv * f_r - J_dot * v_current;
    H0_        = J.transpose() * J;
    g0_        = -J.transpose() * target_l0_;
    H0_.diagonal().array() += 1e-9;

    const double dt_x3    = 3.0 * dt_;
    const double dt_sq_x9 = 9.0 * dt_ * dt_;

    if constexpr (kEnableLevel0Constraints) {
        C0_.block(0, 0, n_joints_, n_joints_).setIdentity();
        u0_.segment(0, n_joints_) = (v_max - v_current) / dt_x3;
        l0_.segment(0, n_joints_) = (v_min - v_current) / dt_x3;

        C0_.block(n_joints_, 0, n_joints_, n_joints_).setIdentity();
        u0_.segment(n_joints_, n_joints_) = (q_max - q_current - v_current * dt_x3) / dt_sq_x9;
        l0_.segment(n_joints_, n_joints_) = (q_min - q_current - v_current * dt_x3) / dt_sq_x9;

        if constexpr (kEnableLevel0TorqueConstraints) {
            C0_.block(2 * n_joints_, 0, n_joints_, n_joints_) = M;
            u0_.segment(2 * n_joints_, n_joints_)             = tau_max;
            l0_.segment(2 * n_joints_, n_joints_)             = tau_min;
        }
    }

    if (verbose) {
        std::cout << "[HQP] solving level 0 QP" << std::endl;
    }

    const bool use_closed_form_level0 = kEnableLevel0ClosedFormSolve && !kEnableLevel0Constraints;
    bool       used_closed_form_level0 = false;
    const auto level0_start = std::chrono::steady_clock::now();
    if (use_closed_form_level0) {
        used_closed_form_level0 = solveClosedForm(H0_, g0_, &result_.q_ddot_task_optimal);
    }
    if (used_closed_form_level0) {
        const auto level0_end = std::chrono::steady_clock::now();
        result_.level0_status          = kClosedFormSolvedFlag;
        result_.level0_qp_status_flag  = result_.level0_status;
        result_.level0_status_text     = "CLOSED_FORM_SOLVED";
        result_.level0_iter            = 0;
        result_.level0_solve_time_us   = elapsedUs(level0_start, level0_end);
        result_.level0_solution_finite = true;
    }
    else {
        if (verbose && use_closed_form_level0) {
            std::cout << "[HQP] closed-form level 0 solve failed, falling back to ProxQP" << std::endl;
        }

        qp_l0_->init(H0_, g0_, Eigen::MatrixXd(), Eigen::VectorXd(), C0_, l0_, u0_);
        qp_l0_->solve();
        const auto level0_end = std::chrono::steady_clock::now();

        result_.q_ddot_task_optimal   = qp_l0_->results.x;
        result_.level0_status         = qpStatusToFlag(qp_l0_->results.info.status);
        result_.level0_qp_status_flag = result_.level0_status;
        result_.level0_status_text    = qpStatusToString(qp_l0_->results.info.status);
        result_.level0_iter           = static_cast<long long>(qp_l0_->results.info.iter);
        result_.level0_solve_time_us  = elapsedUs(level0_start, level0_end);
        result_.level0_solution_finite = vectorIsFinite(result_.q_ddot_task_optimal);
    }
    result_.level0_action_flag = HQP_ACTION_ACCEPTED;
    if (!result_.level0_solution_finite) {
        result_.level0_action_flag = HQP_ACTION_FALLBACK_NONFINITE;
        result_.q_ddot_task_optimal.setZero(n_joints_);
        result_.level0_solution_finite = true;
    }
    else if (!used_closed_form_level0 && !qpStatusIsAcceptable(qp_l0_->results.info.status)) {
        result_.level0_action_flag = HQP_ACTION_FALLBACK_BAD_STATUS;
        result_.q_ddot_task_optimal.setZero(n_joints_);
    }
    result_.level0_bound_violation =
        maxBoundViolation(C0_ * result_.q_ddot_task_optimal, l0_, u0_);
    result_.level0_action_status = actionFlagToString(result_.level0_action_flag);

    const bool level0_ok = result_.level0_action_flag == HQP_ACTION_ACCEPTED;

    if (level0_ok && kEnableLevel1QP) {
        if (verbose) {
            std::cout << "[HQP] building level 1 QP" << std::endl;
        }

        // Level 1 solves a null-space correction y, with x_final = x_l0 + N * y.
        const Eigen::VectorXd& x_task_opt = result_.q_ddot_task_optimal;

        H1_.setIdentity();
        g1_ = -q_ddot_null_desired;

        if constexpr (kEnableLevel1Constraints) {
            C1_level1.block(0, 0, n_joints_, n_joints_) = N;
            l1_level1.segment(0, n_joints_) =
                l0_.segment(0, n_joints_) - x_task_opt -
                Eigen::VectorXd::Constant(n_joints_, level1_constraint_relaxation);
            u1_level1.segment(0, n_joints_) =
                u0_.segment(0, n_joints_) - x_task_opt +
                Eigen::VectorXd::Constant(n_joints_, level1_constraint_relaxation);

            C1_level1.block(n_joints_, 0, n_joints_, n_joints_) = N;
            l1_level1.segment(n_joints_, n_joints_) =
                l0_.segment(n_joints_, n_joints_) - x_task_opt -
                Eigen::VectorXd::Constant(n_joints_, level1_constraint_relaxation);
            u1_level1.segment(n_joints_, n_joints_) =
                u0_.segment(n_joints_, n_joints_) - x_task_opt +
                Eigen::VectorXd::Constant(n_joints_, level1_constraint_relaxation);

            if constexpr (kEnableLevel1TorqueConstraints) {
                C1_level1.block(2 * n_joints_, 0, n_joints_, n_joints_) = M * N;
                l1_level1.segment(2 * n_joints_, n_joints_) =
                    tau_min - M * x_task_opt -
                    Eigen::VectorXd::Constant(n_joints_, level1_constraint_relaxation);
                u1_level1.segment(2 * n_joints_, n_joints_) =
                    tau_max - M * x_task_opt +
                    Eigen::VectorXd::Constant(n_joints_, level1_constraint_relaxation);
            }
        }

        result_.level1_zero_feasibility_violation = zeroFeasibilityViolation(l1_level1, u1_level1);

        if (verbose) {
            std::cout << "[HQP] solving level 1 QP" << std::endl;
        }

        qp_l1_->init(H1_, g1_, Eigen::MatrixXd(), Eigen::VectorXd(), C1_level1, l1_level1, u1_level1);
        const auto level1_start = std::chrono::steady_clock::now();
        qp_l1_->solve();
        const auto level1_end = std::chrono::steady_clock::now();

        result_.q_ddot_null_optimal   = qp_l1_->results.x;
        result_.level1_status         = qpStatusToFlag(qp_l1_->results.info.status);
        result_.level1_qp_status_flag = result_.level1_status;
        result_.level1_status_text    = qpStatusToString(qp_l1_->results.info.status);
        result_.level1_iter           = static_cast<long long>(qp_l1_->results.info.iter);
        result_.level1_solve_time_us  = elapsedUs(level1_start, level1_end);
        result_.level1_solution_finite = vectorIsFinite(result_.q_ddot_null_optimal);

        result_.level1_action_flag = HQP_ACTION_ACCEPTED;
        if (result_.level1_solve_time_us > kLevel1SolveTimeoutUs) {
            result_.level1_action_flag = HQP_ACTION_FALLBACK_TIMEOUT;
            result_.q_ddot_null_optimal.setZero(n_joints_);
            result_.level1_solution_finite = true;
        }
        else if (!result_.level1_solution_finite) {
            result_.level1_action_flag = HQP_ACTION_FALLBACK_NONFINITE;
            result_.q_ddot_null_optimal.setZero(n_joints_);
            result_.level1_solution_finite = true;
        }
        else if (!qpStatusIsAcceptable(qp_l1_->results.info.status)) {
            result_.level1_action_flag = HQP_ACTION_FALLBACK_BAD_STATUS;
            result_.q_ddot_null_optimal.setZero(n_joints_);
        }
        result_.level1_action_status = actionFlagToString(result_.level1_action_flag);
    }
    else if (!level0_ok) {
        result_.level1_status                    = qpStatusToFlag(QPSolverOutput::PROXQP_NOT_RUN);
        result_.level1_qp_status_flag            = result_.level1_status;
        result_.level1_status_text               = qpStatusToString(QPSolverOutput::PROXQP_NOT_RUN);
        result_.level1_action_flag               = HQP_ACTION_SKIPPED_UPSTREAM_FAILURE;
        result_.level1_action_status             = actionFlagToString(result_.level1_action_flag);
        result_.level1_iter                      = 0;
        result_.level1_solve_time_us             = 0.0;
        result_.level1_solution_finite           = true;
        result_.level1_zero_feasibility_violation = 0.0;

        if (verbose) {
            std::cout << "[HQP] skipping level 1 because level 0 degraded" << std::endl;
        }
    }
    else {
        result_.q_ddot_null_optimal              = Eigen::VectorXd::Zero(n_joints_);
        result_.level1_status                    = qpStatusToFlag(QPSolverOutput::PROXQP_NOT_RUN);
        result_.level1_qp_status_flag            = result_.level1_status;
        result_.level1_status_text               = qpStatusToString(QPSolverOutput::PROXQP_NOT_RUN);
        result_.level1_action_flag               = HQP_ACTION_DISABLED;
        result_.level1_action_status             = actionFlagToString(result_.level1_action_flag);
        result_.level1_iter                      = 0;
        result_.level1_solve_time_us             = 0.0;
        result_.level1_solution_finite           = true;
        result_.level1_zero_feasibility_violation = 0.0;
    }

    auto setOverallStatus = [&](const HQPSolveStatus status) {
        result_.overall_flag   = static_cast<int32_t>(status);
        result_.overall_status = solveStatusToString(status);
    };
    if (!level0_ok) {
        setOverallStatus(HQP_SOLVE_L0_DEGRADED);
    }
    else if constexpr (kEnableLevel1QP) {
        switch (result_.level1_action_flag) {
            case HQP_ACTION_ACCEPTED:
                setOverallStatus(HQP_SOLVE_OK);
                break;
            case HQP_ACTION_FALLBACK_TIMEOUT:
                setOverallStatus(HQP_SOLVE_L1_TIMEOUT_FALLBACK_L0);
                break;
            case HQP_ACTION_FALLBACK_NONFINITE:
                setOverallStatus(HQP_SOLVE_L1_NONFINITE_FALLBACK_L0);
                break;
            default:
                setOverallStatus(HQP_SOLVE_L1_STATUS_FALLBACK_L0);
                break;
        }
    }
    else {
        setOverallStatus(HQP_SOLVE_L1_DISABLED);
    }

    result_.solved = level0_ok;
    result_.using_fallback = !level0_ok ||
                             (kEnableLevel1QP && result_.level1_action_flag != HQP_ACTION_ACCEPTED);
    result_.total_qp_solve_time_us = result_.level0_solve_time_us + result_.level1_solve_time_us;

    if (verbose) {
        std::cout << "[HQP] solve done"
                  << " level0=" << result_.level0_status_text
                  << " level1=" << result_.level1_status_text
                  << " overall=" << result_.overall_status << std::endl;
    }

    return result_;
}
