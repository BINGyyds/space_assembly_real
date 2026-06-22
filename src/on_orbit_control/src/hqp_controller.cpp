#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include "on_orbit_control/hqp_controller.h"

#include <pluginlib/class_list_macros.h>
#include <ros/console.h>

namespace on_orbit_control {

namespace {

constexpr bool kUsePinocchioMassMatrix = false;
constexpr bool kForceTorqueImpedanceFallback = true;
constexpr double kPinocchioMassZeroTolerance = 1e-10;

struct OperationalSpaceTerms
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    control::Matrix6d   lambda                    = control::Matrix6d::Zero();
    control::Matrix6d   lambda_inverse            = control::Matrix6d::Zero();
    control::Matrix7x6d mass_weighted_pseudo_inverse = control::Matrix7x6d::Zero();
    control::Matrix7d   acceleration_nullspace_projector = control::Matrix7d::Identity();
    control::Matrix7d   torque_nullspace_projector       = control::Matrix7d::Identity();
};

struct JointMap
{
    std::array<int, 7> q_index{};
    std::array<int, 7> v_index{};
};

Eigen::Vector3d clampSymmetric(const Eigen::Vector3d& value, double limit)
{
    if (!std::isfinite(limit) || limit <= 0.0) {
        return value;
    }
    return value.cwiseMax(Eigen::Vector3d::Constant(-limit)).cwiseMin(Eigen::Vector3d::Constant(limit));
}

control::Matrix7d computeTorqueNullspaceProjector(const control::Matrix6x7d& jacobian,
                                                  const control::Matrix7x6d& pseudo_inverse)
{
    return control::Matrix7d::Identity() - jacobian.transpose() * pseudo_inverse.transpose();
}

control::Matrix7d regularizeMassMatrix(const control::Matrix7d& mass)
{
    return 0.5 * (mass + mass.transpose());
}

JointMap buildArmJointMap(const pinocchio::Model& model, const std::string& arm_id)
{
    JointMap joint_map;
    for (int i = 0; i < 7; ++i) {
        const std::string joint_name = arm_id + "_joint" + std::to_string(i + 1);
        if (!model.existJointName(joint_name)) {
            throw std::runtime_error("Pinocchio model is missing joint: " + joint_name);
        }
        const pinocchio::JointIndex joint_id = model.getJointId(joint_name);
        const auto&                 joint    = model.joints[joint_id];
        if (joint.nq() != 1 || joint.nv() != 1) {
            throw std::runtime_error("Joint " + joint_name + " is not 1-DoF in the loaded model.");
        }
        joint_map.q_index[static_cast<std::size_t>(i)] = joint.idx_q();
        joint_map.v_index[static_cast<std::size_t>(i)] = joint.idx_v();
    }
    return joint_map;
}

Eigen::VectorXd buildPinocchioConfiguration(const JointMap& joint_map, const control::Vector7d& q, int nq)
{
    Eigen::VectorXd pin_q = Eigen::VectorXd::Zero(nq);
    for (std::size_t i = 0; i < joint_map.q_index.size(); ++i) {
        pin_q[joint_map.q_index[i]] = q[static_cast<Eigen::Index>(i)];
    }
    return pin_q;
}

control::Matrix7d selectArmBlock(const Eigen::MatrixXd& matrix, const JointMap& joint_map)
{
    control::Matrix7d selected = control::Matrix7d::Zero();
    for (std::size_t row = 0; row < joint_map.v_index.size(); ++row) {
        for (std::size_t col = 0; col < joint_map.v_index.size(); ++col) {
            selected(static_cast<Eigen::Index>(row), static_cast<Eigen::Index>(col)) =
                matrix(joint_map.v_index[row], joint_map.v_index[col]);
        }
    }
    return selected;
}

bool isNearlyZeroMassMatrix(const control::Matrix7d& mass)
{
    return mass.cwiseAbs().maxCoeff() <= kPinocchioMassZeroTolerance;
}

OperationalSpaceTerms computeOperationalSpaceTerms(const control::Matrix6x7d& jacobian,
                                                   const control::Matrix7d&   mass,
                                                   double                     damping)
{
    OperationalSpaceTerms terms;

    const double nonnegative_damping = std::max(0.0, damping);
    const Eigen::LDLT<control::Matrix7d> mass_ldlt(regularizeMassMatrix(mass));
    const control::Matrix7x6d mass_inverse_jacobian_transpose = mass_ldlt.solve(jacobian.transpose());

    terms.lambda_inverse = jacobian * mass_inverse_jacobian_transpose +
                           nonnegative_damping * control::Matrix6d::Identity();

    const Eigen::LDLT<control::Matrix6d> lambda_ldlt(terms.lambda_inverse);
    terms.lambda = lambda_ldlt.solve(control::Matrix6d::Identity());
    terms.mass_weighted_pseudo_inverse = mass_inverse_jacobian_transpose * terms.lambda;
    terms.acceleration_nullspace_projector =
        control::Matrix7d::Identity() - terms.mass_weighted_pseudo_inverse * jacobian;
    terms.torque_nullspace_projector =
        computeTorqueNullspaceProjector(jacobian, terms.mass_weighted_pseudo_inverse);
    return terms;
}

}   // namespace

struct HqpController::PinocchioMassContext
{
    pinocchio::Model                 model;
    std::unique_ptr<pinocchio::Data> data;
    JointMap                         joint_map;
};

HqpController::HqpController()
    : BaseController("hqp")
{
    // Panda joint position limits (rad) from Franka Emika specification / URDF.
    q_min_ << -2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973;
    q_max_ << 2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973;
    // Panda joint velocity limits (rad/s) — continuous operation limits.
    v_min_ << -0.3, -0.3, -0.3, -0.3, -0.35, -0.35, -0.35;
    v_max_ << 0.3, 0.3, 0.3, 0.3, 0.35, 0.35, 0.35;
    // Panda joint torque limits (Nm) — per-joint maximum.
    tau_min_ << -87.0, -87.0, -87.0, -87.0, -12.0, -12.0, -12.0;
    tau_max_ << 87.0, 87.0, 87.0, 87.0, 12.0, 12.0, 12.0;
}

HqpController::~HqpController() = default;

bool HqpController::init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle)
{
    if (!BaseController::init(robot_hw, node_handle)) {
        return false;
    }

    ControllerTuning& tuning = mutableTuning();
    loadSharedTrackingTuning(node_handle);
    node_handle.param("wrench_feedforward_scale", tuning.wrench_feedforward_scale, tuning.wrench_feedforward_scale);
    node_handle.param(
        "body_jacobian_dot_filter_alpha", tuning.body_jacobian_dot_filter_alpha, tuning.body_jacobian_dot_filter_alpha);
    node_handle.param("hqp_solver_dt", tuning.hqp_solver_dt, tuning.hqp_solver_dt);
    node_handle.param(
        "hqp_manipulability_threshold", tuning.hqp_manipulability_threshold, tuning.hqp_manipulability_threshold);
    node_handle.param("hqp_sigma_threshold", tuning.hqp_sigma_threshold, tuning.hqp_sigma_threshold);
    node_handle.param("hqp_sigma_gradient_step", tuning.hqp_sigma_gradient_step, tuning.hqp_sigma_gradient_step);
    node_handle.param(
        "hqp_singularity_gain_scale", tuning.hqp_singularity_gain_scale, tuning.hqp_singularity_gain_scale);
    node_handle.param("hqp_high_manipulability_damping_gain",
                      tuning.hqp_high_manipulability_damping_gain,
                      tuning.hqp_high_manipulability_damping_gain);
    node_handle.param("hqp_near_singularity_damping_gain",
                      tuning.hqp_near_singularity_damping_gain,
                      tuning.hqp_near_singularity_damping_gain);
    if constexpr (kForceTorqueImpedanceFallback) {
        ROS_WARN_STREAM(controllerName()
                        << ": force_torque_impedance_fallback is enabled at compile time; HQP solve path will be bypassed");
    }

    if (tuning.body_jacobian_dot_filter_alpha < 0.0 || tuning.body_jacobian_dot_filter_alpha > 1.0) {
        ROS_WARN_STREAM(controllerName() << ": body_jacobian_dot_filter_alpha should be in [0, 1], clamping");
        tuning.body_jacobian_dot_filter_alpha = std::max(0.0, std::min(tuning.body_jacobian_dot_filter_alpha, 1.0));
    }

    if constexpr (kUsePinocchioMassMatrix) {
        std::string arm_id;
        if (!node_handle.getParam("arm_id", arm_id)) {
            ROS_ERROR_STREAM(controllerName() << ": missing required parameter `arm_id` for Pinocchio mass model");
            return false;
        }

        std::string urdf_param;
        node_handle.param<std::string>("pinocchio_compare_urdf_param", urdf_param, "/robot_description");

        std::string urdf_xml;
        if (!node_handle.getParam(urdf_param, urdf_xml) || urdf_xml.empty()) {
            ROS_ERROR_STREAM(controllerName() << ": failed to read Pinocchio mass model URDF from `" << urdf_param
                                              << "`");
            return false;
        }

        try {
            pinocchio_mass_context_ = std::make_unique<PinocchioMassContext>();
            pinocchio::urdf::buildModelFromXML(urdf_xml, pinocchio_mass_context_->model);
            pinocchio_mass_context_->data = std::make_unique<pinocchio::Data>(pinocchio_mass_context_->model);
            pinocchio_mass_context_->joint_map = buildArmJointMap(pinocchio_mass_context_->model, arm_id);
            ROS_WARN_STREAM(controllerName() << ": using Pinocchio mass matrix for HQP mass-dependent terms");
        }
        catch (const std::exception& exception) {
            ROS_ERROR_STREAM(controllerName() << ": failed to initialize Pinocchio mass model: "
                                              << exception.what());
            return false;
        }
    }

#ifdef ON_ORBIT_HAS_HQP_SOLVER
    const double solver_dt = tuning.hqp_solver_dt > 0.0 ? tuning.hqp_solver_dt : 1e-3;
    if (tuning.hqp_solver_dt <= 0.0) {
        ROS_WARN_STREAM(controllerName() << ": invalid hqp_solver_dt=" << tuning.hqp_solver_dt
                                         << ", fallback to 1e-3 s");
    }
    hqp_solver_ = std::make_unique<HQPSolver>(static_cast<int>(control::kJointDof), solver_dt);
    ROS_INFO_STREAM(controllerName() << ": HQP solver enabled with body-frame impedance task");
#else
    ROS_WARN_STREAM(controllerName() << ": HQP solver is unavailable, falling back to body-frame torque impedance");
#endif
    return true;
}

const char* HqpController::controllerName() const
{
    return "HqpController";
}

BaseController::ControllerTuning HqpController::defaultTuning() const
{
    ControllerTuning tuning;
    // HQP-specific tuning.
    tuning.wrench_feedforward_scale = 0.0;

    tuning.external_force_filter_alpha          = 0.6;
    tuning.body_jacobian_dot_filter_alpha       = 0.2;
    tuning.hqp_solver_dt                        = 1e-3;
    tuning.hqp_manipulability_threshold         = 0.1;
    tuning.hqp_sigma_threshold                  = 0.1;
    tuning.hqp_sigma_gradient_step              = 1e-5;
    tuning.hqp_singularity_gain_scale           = 2000.0;
    tuning.hqp_high_manipulability_damping_gain = 10.0;
    tuning.hqp_near_singularity_damping_gain    = 1.0;
    return tuning;
}

void HqpController::onStarting(const franka::RobotState& initial_state)
{
    previous_body_jacobian_.setZero();
    filtered_body_jacobian_dot_.setZero();
    has_previous_body_jacobian_ = false;

    // 积分项
    BaseController::onStarting(initial_state);
    integrated_error_.setZero();
}

void HqpController::updateCommand(const ros::Time& /*time*/, const ros::Duration& period,
                                  const control::FrankaModelData& model_data, const ReferenceCommand& /*reference*/,
                                  const ReferencePointCommand& active_point, CommandOutput* command_output)
{
    if (command_output == nullptr) {
        return;
    }

    control::Vector7d joint_command = control::Vector7d::Zero();
    if (active_point.has_joint_velocity) {
        joint_command += math::arrayToVector7(active_point.joint_velocity);
    }

    const bool has_cartesian     = hasCartesianReference(active_point);
    const bool has_joint_posture = active_point.has_joint_position;
    if (!has_cartesian && !has_joint_posture) {
        writeJointVelocityCommand(joint_command, command_output);
        return;
    }

    const control::CartesianReference cartesian_reference = buildCartesianReference(active_point);

    control::Matrix7d selected_mass = model_data.mass;
    if constexpr (kUsePinocchioMassMatrix) {
        if (pinocchio_mass_context_ == nullptr || pinocchio_mass_context_->data == nullptr) {
            ROS_WARN_THROTTLE(1.0,
                              "%s: Pinocchio mass model unavailable, falling back to Franka mass matrix",
                              controllerName());
        }
        else {
            const Eigen::VectorXd pin_q =
                buildPinocchioConfiguration(pinocchio_mass_context_->joint_map,
                                            model_data.q,
                                            pinocchio_mass_context_->model.nq);
            pinocchio::crba(pinocchio_mass_context_->model, *pinocchio_mass_context_->data, pin_q);
            pinocchio_mass_context_->data->M.triangularView<Eigen::StrictlyLower>() =
                pinocchio_mass_context_->data->M.transpose().triangularView<Eigen::StrictlyLower>();
            const control::Matrix7d pin_mass =
                selectArmBlock(pinocchio_mass_context_->data->M, pinocchio_mass_context_->joint_map);
            if (isNearlyZeroMassMatrix(pin_mass)) {
                ROS_WARN_THROTTLE(1.0,
                                  "%s: Pinocchio mass matrix is near zero, falling back to Franka mass matrix",
                                  controllerName());
            }
            else {
                selected_mass = pin_mass;
            }
        }
    }

    const control::Matrix6x7d& body_jacobian = model_data.jacobian_body;
    control::Matrix6x7d        body_jacobian_dot = control::Matrix6x7d::Zero();
    if (has_previous_body_jacobian_ && period.toSec() > 1e-9) {
        const control::Matrix6x7d raw_body_jacobian_dot = (body_jacobian - previous_body_jacobian_) / period.toSec();
        const double              body_jacobian_dot_filter_alpha =
            std::max(0.0, std::min(tuning().body_jacobian_dot_filter_alpha, 1.0));
        filtered_body_jacobian_dot_ = body_jacobian_dot_filter_alpha * raw_body_jacobian_dot +
                                      (1.0 - body_jacobian_dot_filter_alpha) * filtered_body_jacobian_dot_;
        body_jacobian_dot = filtered_body_jacobian_dot_;
    }
    else {
        filtered_body_jacobian_dot_.setZero();
    }
    previous_body_jacobian_     = body_jacobian;
    has_previous_body_jacobian_ = true;
    const OperationalSpaceTerms operational_space_terms =
        computeOperationalSpaceTerms(body_jacobian, selected_mass, tuning().pseudoinverse_damping);
    const auto makeTaskStiffnessMatrix = [&](double alpha) {
        control::Matrix6d stiffness = control::Matrix6d::Zero();
        stiffness.topLeftCorner<3, 3>() =
            ((1.0 - alpha) * translationalStiffnessVector()).asDiagonal();
        stiffness.bottomRightCorner<3, 3>() =
            Eigen::Vector3d::Constant(tuning().rotational_stiffness).asDiagonal();
        return stiffness;
    };

    auto run_torque_impedance_fallback = [&]() {

        const double            alpha          = contactAlpha();

        const control::TrackingError6d tracking_error =
            math::computeUnifiedBodyTrackingError(model_data, cartesian_reference);

        if (period.toSec() > 0.0) {
            integrated_error_ += period.toSec() * tracking_error.pose;
            integrated_error_.head<3>() =
                clampSymmetric(integrated_error_.head<3>(), tuning().translational_integral_limit);
            integrated_error_.tail<3>() =
                clampSymmetric(integrated_error_.tail<3>(), tuning().rotational_integral_limit);
        }

        control::Vector6d integral_wrench = control::Vector6d::Zero();
        integral_wrench.head<3>() = tuning().translational_integral_gain * integrated_error_.head<3>();
        integral_wrench.tail<3>() = tuning().rotational_integral_gain * integrated_error_.tail<3>();

        const control::Matrix6d K_r = makeTaskStiffnessMatrix(alpha);
        const control::Matrix6d D_r =
            math::makeDiagonalTaskMatrix(tuning().translational_damping, tuning().rotational_damping);
        
        control::Vector6d task_wrench = -K_r * tracking_error.pose - D_r * tracking_error.twist - integral_wrench;

        // Compensate the body-frame kinematic drift term when HQP falls back to torque impedance.
        task_wrench -= operational_space_terms.lambda * (body_jacobian_dot * model_data.dq);

        if (cartesian_reference.has_body_acceleration || cartesian_reference.has_acceleration) {
            task_wrench += operational_space_terms.lambda * math::desiredBodyAcceleration(cartesian_reference);
        }

        if (cartesian_reference.has_wrench) {
            task_wrench += tuning().wrench_feedforward_scale * cartesian_reference.wrench;
        }

        const control::Vector7d tau_task = body_jacobian.transpose() * task_wrench;

        const control::Vector7d desired_joint_position =
            active_point.has_joint_position ? cartesian_reference.joint_position : nullspace_target_joint_position_;

        const control::Vector7d posture_error = desired_joint_position - model_data.q;
        const control::Vector7d nullspace_torque =
            tuning().nullspace_stiffness * posture_error - tuning().nullspace_damping * model_data.dq;
        const control::Vector7d tau_nullspace =
            operational_space_terms.torque_nullspace_projector * nullspace_torque;

        command_output->desired_joint_torque = tau_task + tau_nullspace + model_data.coriolis;
        command_output->use_direct_torque    = true;
    };

    if constexpr (kForceTorqueImpedanceFallback) {
        command_output->has_hqp_solver_state = true;
#ifdef ON_ORBIT_HAS_HQP_SOLVER
        command_output->hqp_solver_available = hqp_solver_ != nullptr;
#else
        command_output->hqp_solver_available = false;
#endif
        command_output->hqp_solve_status = -2;
        command_output->hqp_solve_status_text = "FORCED_TORQUE_IMPEDANCE_FALLBACK";
        command_output->hqp_degraded = true;
        command_output->hqp_level0_qp_status = -1;
        command_output->hqp_level1_qp_status = -1;
        ROS_WARN_THROTTLE(
            1.0,
            "%s: force_torque_impedance_fallback is enabled at compile time, bypassing HQP solve and using body-frame torque impedance",
            controllerName());
        run_torque_impedance_fallback();
        return;
    }

#ifndef ON_ORBIT_HAS_HQP_SOLVER
    command_output->has_hqp_solver_state = true;
    command_output->hqp_solver_available = false;
    command_output->hqp_solve_status = -1;
    command_output->hqp_solve_status_text = "SOLVER_UNAVAILABLE";
    command_output->hqp_degraded = true;
    command_output->hqp_level0_qp_status = -1;
    command_output->hqp_level1_qp_status = -1;
    ROS_WARN_THROTTLE(1.0, "%s: HQP solver unavailable, using body-frame torque impedance fallback", controllerName());
    run_torque_impedance_fallback();
    return;
#else
    if (!hqp_solver_) {
        command_output->has_hqp_solver_state = true;
        command_output->hqp_solver_available = false;
        command_output->hqp_solve_status = -1;
        command_output->hqp_solve_status_text = "SOLVER_HANDLE_MISSING";
        command_output->hqp_degraded = true;
        command_output->hqp_level0_qp_status = -1;
        command_output->hqp_level1_qp_status = -1;
        ROS_WARN_THROTTLE(
            1.0, "%s: HQP solver handle missing, using body-frame torque impedance fallback", controllerName());
        run_torque_impedance_fallback();
        return;
    }

    const control::TrackingError6d tracking_error = math::computeUnifiedBodyTrackingError(model_data, cartesian_reference);
   const control::Vector6d desired_body_acceleration = math::desiredBodyAcceleration(cartesian_reference);

    const control::Vector6d& contact_wrench = externalWrench();
    const double             alpha          = contactAlpha();

    const control::Matrix6d K_r = makeTaskStiffnessMatrix(alpha);
    const control::Matrix6d D_r =
        math::makeDiagonalTaskMatrix(tuning().translational_damping, tuning().rotational_damping);
    
    if (period.toSec() > 0.0) {
        integrated_error_ += period.toSec() * tracking_error.pose;
        integrated_error_.head<3>() = clampSymmetric(integrated_error_.head<3>(), tuning().translational_integral_limit);
        integrated_error_.tail<3>() = clampSymmetric(integrated_error_.tail<3>(), tuning().rotational_integral_limit);
    }

    control::Vector6d integral_wrench = control::Vector6d::Zero();
    integral_wrench.head<3>() = tuning().translational_integral_gain * integrated_error_.head<3>();
    integral_wrench.tail<3>() = tuning().rotational_integral_gain * integrated_error_.tail<3>();

    
    const control::Vector6d f_r = - K_r * tracking_error.pose  - D_r * tracking_error.twist - integral_wrench;

    control::Vector7d q_ddot_null_desired = control::Vector7d::Zero();
        const control::Vector7d desired_joint_position =
            active_point.has_joint_position ? cartesian_reference.joint_position : nullspace_target_joint_position_;
        const control::Vector7d posture_error = desired_joint_position - model_data.q;


    if (math::computeManipulability(body_jacobian) > tuning().hqp_manipulability_threshold) {
        q_ddot_null_desired = tuning().nullspace_stiffness * posture_error - tuning().hqp_high_manipulability_damping_gain * model_data.dq;
    }
    else {
        const double            sigma_min = math::computeSigmaMin(body_jacobian);
        const control::Vector7d grad_sigma_min =
            math::computeSigmaMinGradient(model_data.q, model_data, modelHandle(), tuning().hqp_sigma_gradient_step);
        const double eta = std::max(
            0.0,
            std::min((tuning().hqp_sigma_threshold - sigma_min) / std::max(tuning().hqp_sigma_threshold, 1e-9), 1.0));

        control::Vector7d singularity_dir      = grad_sigma_min;
        const double      singularity_dir_norm = singularity_dir.norm();
        if (singularity_dir_norm > 1e-10) {
            singularity_dir /= singularity_dir_norm;
        }
        else {
            singularity_dir.setZero();
        }


        q_ddot_null_desired = tuning().nullspace_stiffness * posture_error 
                            - tuning().hqp_near_singularity_damping_gain * model_data.dq ;
                            //+ tuning().hqp_singularity_gain_scale * eta * singularity_dir;
    }

    //body_jacobian_dot.setZero();
    // on_orbit_control::math::desired_body_acceleration.setZero();

    Eigen::VectorXd q_current = model_data.q;
    Eigen::VectorXd v_current = model_data.dq;

    Eigen::MatrixXd mass = selected_mass;

    const HQPResult hqp_result = hqp_solver_->solve(q_current,
                                                    v_current,
                                                    body_jacobian,
                                                    body_jacobian_dot,
                                                    mass,
                                                    operational_space_terms.acceleration_nullspace_projector,
                                                    operational_space_terms.lambda_inverse,
                                                    f_r,
                                                    desired_body_acceleration,
                                                    q_ddot_null_desired,
                                                    q_min_,
                                                    q_max_,
                                                    v_min_,
                                                    v_max_,
                                                    tau_min_,
                                                    tau_max_);
    command_output->has_hqp_solver_state = true;
    command_output->hqp_solver_available = hqp_result.solver_available;
    command_output->hqp_solve_status = hqp_result.overall_flag;
    command_output->hqp_solve_status_text = hqp_result.overall_status;
    command_output->hqp_degraded = hqp_result.using_fallback;
    command_output->hqp_level0_qp_status = hqp_result.level0_status;
    command_output->hqp_level1_qp_status = hqp_result.level1_status;
    if (!hqp_result.solved) {
        ROS_WARN_THROTTLE(
            1.0, "%s: HQP solve failed, using body-frame torque impedance fallback", controllerName());
        run_torque_impedance_fallback();
        return;
    }
    if (hqp_result.using_fallback) {
        ROS_WARN_THROTTLE(1.0,
                          "%s: HQP solved in degraded mode (%s), using L0-priority command",
                          controllerName(),
                          hqp_result.overall_status.c_str());
    }

    const control::Vector7d q_ddot_task_optimal = hqp_result.q_ddot_task_optimal.head<control::kJointDof>();
    const control::Vector7d q_ddot_null_optimal = hqp_result.q_ddot_null_optimal.head<control::kJointDof>();

    const control::Vector7d q_ddot_cmd =
        q_ddot_task_optimal + operational_space_terms.acceleration_nullspace_projector * q_ddot_null_optimal;
    const control::Vector7d tau_cmd = selected_mass * q_ddot_cmd;
    const control::Vector7d tau_final  = tau_cmd + model_data.coriolis;

    command_output->desired_joint_torque = tau_final;
    command_output->use_direct_torque    = true;
#endif
}

}   // namespace on_orbit_control

PLUGINLIB_EXPORT_CLASS(on_orbit_control::HqpController, controller_interface::ControllerBase)
