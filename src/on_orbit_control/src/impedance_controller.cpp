#include <array>
#include <cmath>
#include <stdexcept>

#include <Eigen/Core>
#include <pinocchio/algorithm/crba.hpp>
#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include "on_orbit_control/impedance_controller.h"

#include <pluginlib/class_list_macros.h>
#include <ros/console.h>

namespace on_orbit_control {

namespace {

constexpr bool kUsePinocchioMassMatrix = false;
constexpr double kPinocchioMassZeroTolerance = 1e-12;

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

}   // namespace

struct ImpedanceController::PinocchioMassContext
{
    pinocchio::Model                 model;
    std::unique_ptr<pinocchio::Data> data;
    JointMap                         joint_map;
};

ImpedanceController::ImpedanceController()
    : BaseController("imp")
{}

ImpedanceController::~ImpedanceController() = default;

bool ImpedanceController::init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle)
{
    if (!BaseController::init(robot_hw, node_handle)) {
        return false;
    }

    ControllerTuning& tuning = mutableTuning();
    loadSharedTrackingTuning(node_handle);
    node_handle.param("wrench_feedforward_scale", tuning.wrench_feedforward_scale, tuning.wrench_feedforward_scale);
    node_handle.param("translational_error_clip", translational_error_clip_, translational_error_clip_);
    node_handle.param("rotational_error_clip", rotational_error_clip_, rotational_error_clip_);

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
            ROS_WARN_STREAM(controllerName() << ": using Pinocchio mass matrix for impedance mass-dependent terms");
        }
        catch (const std::exception& exception) {
            ROS_ERROR_STREAM(controllerName() << ": failed to initialize Pinocchio mass model: "
                                              << exception.what());
            return false;
        }
    }

    ROS_INFO_STREAM(controllerName() << ": classical Cartesian impedance torque mode enabled");
    return true;
}

void ImpedanceController::onStarting(const franka::RobotState& initial_state)
{
    BaseController::onStarting(initial_state);
    integrated_error_.setZero();
}

const char* ImpedanceController::controllerName() const
{
    return "ImpedanceController";
}

BaseController::ControllerTuning ImpedanceController::defaultTuning() const
{
    ControllerTuning tuning;
    tuning.wrench_feedforward_scale = 1.0; // 前馈力矩缩放
    return tuning;
}

void ImpedanceController::updateCommand(const ros::Time& /*time*/, const ros::Duration& period,
                                        const control::FrankaModelData& model_data,
                                        const ReferenceCommand& /*reference*/,
                                        const ReferencePointCommand& active_point,
                                        CommandOutput* command_output)
{
    if (command_output == nullptr) {
        return;
    }

    if (active_point.has_joint_velocity) {
        command_output->desired_joint_velocity = math::arrayToVector7(active_point.joint_velocity);
    }

    const bool has_cartesian = hasCartesianReference(active_point);
    const bool has_joint_posture = active_point.has_joint_position;
    if (!has_cartesian && !has_joint_posture) {
        return;
    }

    const control::CartesianReference cartesian_reference = buildCartesianReference(active_point);
    control::Matrix7d                 selected_mass       = model_data.mass;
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

    const control::ImpedanceMatrices gains =
        math::createImpedanceMatrices(translationalStiffnessVector(),
                                      Eigen::Vector3d::Constant(tuning().rotational_stiffness),
                                      Eigen::Vector3d::Constant(tuning().translational_damping),
                                      Eigen::Vector3d::Constant(tuning().rotational_damping));
    const control::TrackingError6d tracking_error = math::computeDecoupledWorldTrackingError(
        model_data, cartesian_reference, translational_error_clip_, rotational_error_clip_);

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


    // tau_task = J^T * (f_stiffness + f_damping + f_integral + f_feedforward)
    // f_stiffness = -K * (x - x_d) 对应左不变误差
    // f_damping = - D * (\dot{x} - \dot{x}_d)
    

    control::Vector6d task_wrench =
        -gains.stiffness * tracking_error.pose - gains.damping * tracking_error.twist - integral_wrench;

    // if (cartesian_reference.has_acceleration) {
    //     const control::Matrix6d lambda = math::computeOperationalSpaceInertia(
    //         model_data.jacobian, selected_mass, tuning().pseudoinverse_damping);
    //     task_wrench += lambda * cartesian_reference.acceleration;
    // }

    if (cartesian_reference.has_wrench) {
        task_wrench += tuning().wrench_feedforward_scale * cartesian_reference.wrench;
    }

    const control::Vector7d tau_task = model_data.jacobian.transpose() * task_wrench;

    const control::Vector7d desired_joint_position =
        active_point.has_joint_position ? cartesian_reference.joint_position : nullspace_target_joint_position_;

    const control::Matrix7x6d pseudo_inverse = math::computeMassWeightedPseudoInverse(
        model_data.jacobian, selected_mass, tuning().pseudoinverse_damping);

    const control::Matrix7d nullspace_projector =
        computeTorqueNullspaceProjector(model_data.jacobian, pseudo_inverse);

    const control::Vector7d posture_error = desired_joint_position - model_data.q;

    // 零空间力矩
    const control::Vector7d nullspace_torque =
        tuning().nullspace_stiffness * posture_error - tuning().nullspace_damping * model_data.dq;
    const control::Vector7d tau_nullspace = nullspace_projector * nullspace_torque;

    command_output->desired_joint_torque = tau_task  + model_data.coriolis + tau_nullspace;
    command_output->use_direct_torque = true;
}

}   // namespace on_orbit_control

PLUGINLIB_EXPORT_CLASS(on_orbit_control::ImpedanceController, controller_interface::ControllerBase)
