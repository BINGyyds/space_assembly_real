#include "on_orbit_control/base_controller.h"

#include <algorithm>
#include <limits>
#include <utility>

#include <Eigen/Core>
#include <franka_msgs/SetFullCollisionBehavior.h>
#include <geometry_msgs/PoseStamped.h>
#include <ros/console.h>

namespace on_orbit_control {

namespace {

template <size_t N>
std::array<double, N> interpolateArray(const std::array<double, N>& lower,
                                       const std::array<double, N>& upper,
                                       double                       alpha)
{
    std::array<double, N> out{};
    for (size_t i = 0; i < N; ++i) {
        out[i] = (1.0 - alpha) * lower[i] + alpha * upper[i];
    }
    return out;
}

template <size_t N>
void sampleArrayField(bool                         lower_has,
                      const std::array<double, N>& lower_values,
                      bool                         upper_has,
                      const std::array<double, N>& upper_values,
                      double                       alpha,
                      bool*                        out_has,
                      std::array<double, N>*       out_values)
{
    if (out_has == nullptr || out_values == nullptr) {
        return;
    }

    if (lower_has && upper_has) {
        *out_has = true;
        *out_values = interpolateArray(lower_values, upper_values, alpha);
        return;
    }

    if (lower_has) {
        *out_has = true;
        *out_values = lower_values;
        return;
    }

    if (upper_has) {
        *out_has = true;
        *out_values = upper_values;
        return;
    }

    *out_has = false;
    out_values->fill(0.0);
}

std::array<double, 4> canonicalizeQuaternionXyzw(const std::array<double, 4>& quaternion_xyzw)
{
    const Eigen::Quaterniond quaternion = math::normalizedQuaternion(quaternion_xyzw[0],
                                                                     quaternion_xyzw[1],
                                                                     quaternion_xyzw[2],
                                                                     quaternion_xyzw[3]);
    return {quaternion.x(), quaternion.y(), quaternion.z(), quaternion.w()};
}

control::Vector6d computeSharedDebugPoseError(const control::FrankaModelData&       model_data,
                                              const control::CartesianReference& reference)
{
    control::Vector6d pose_error = control::Vector6d::Zero();
    if (!reference.has_pose) {
        return pose_error;
    }

    pose_error.head<3>() = reference.position - model_data.position;

    const Eigen::Matrix3d measured_rotation = model_data.orientation.toRotationMatrix();
    const Eigen::Matrix3d reference_rotation = reference.orientation.toRotationMatrix();
    pose_error.tail<3>() = math::LogSO3(reference_rotation * measured_rotation.transpose());
    return pose_error;
}

void copySampledReferencePoint(const ReferencePointCommand& source,
                               const ros::Duration&        sample_time,
                               ReferencePointCommand*      sampled_point)
{
    if (sampled_point == nullptr) {
        return;
    }

    *sampled_point = ReferencePointCommand{};
    sampled_point->time_from_start = sample_time;

    sampled_point->has_pose = source.has_pose;
    sampled_point->position = source.position;
    sampled_point->orientation_xyzw = source.orientation_xyzw;
    if (sampled_point->has_pose) {
        sampled_point->orientation_xyzw = canonicalizeQuaternionXyzw(sampled_point->orientation_xyzw);
    }

    sampled_point->has_twist = source.has_twist;
    sampled_point->twist = source.twist;

    sampled_point->has_body_twist = source.has_body_twist;
    sampled_point->body_twist = source.body_twist;

    sampled_point->has_acceleration = source.has_acceleration;
    sampled_point->acceleration = source.acceleration;

    sampled_point->has_body_acceleration = source.has_body_acceleration;
    sampled_point->body_acceleration = source.body_acceleration;

    sampled_point->has_wrench = source.has_wrench;
    sampled_point->wrench = source.wrench;

    sampled_point->has_joint_position = source.has_joint_position;
    sampled_point->joint_position = source.joint_position;

    sampled_point->has_joint_velocity = source.has_joint_velocity;
    sampled_point->joint_velocity = source.joint_velocity;
}

void interpolateSampledReferencePoint(const ReferencePointCommand& lower,
                                      const ReferencePointCommand& upper,
                                      double                       alpha,
                                      const ros::Duration&        sample_time,
                                      ReferencePointCommand*      sampled_point)
{
    if (sampled_point == nullptr) {
        return;
    }

    *sampled_point = ReferencePointCommand{};
    sampled_point->time_from_start = sample_time;

    if (lower.has_pose && upper.has_pose) {
        sampled_point->has_pose = true;
        sampled_point->position = interpolateArray(lower.position, upper.position, alpha);

        const Eigen::Quaterniond lower_orientation = math::normalizedQuaternion(lower.orientation_xyzw[0],
                                                                                lower.orientation_xyzw[1],
                                                                                lower.orientation_xyzw[2],
                                                                                lower.orientation_xyzw[3]);
        const Eigen::Quaterniond upper_orientation = math::normalizedQuaternion(upper.orientation_xyzw[0],
                                                                                upper.orientation_xyzw[1],
                                                                                upper.orientation_xyzw[2],
                                                                                upper.orientation_xyzw[3]);
        const Eigen::Quaterniond interpolated_orientation =
            lower_orientation.slerp(alpha, upper_orientation).normalized();
        sampled_point->orientation_xyzw = canonicalizeQuaternionXyzw({
            interpolated_orientation.x(),
            interpolated_orientation.y(),
            interpolated_orientation.z(),
            interpolated_orientation.w(),
        });
    }
    else if (lower.has_pose) {
        sampled_point->has_pose = true;
        sampled_point->position = lower.position;
        sampled_point->orientation_xyzw = canonicalizeQuaternionXyzw(lower.orientation_xyzw);
    }
    else if (upper.has_pose) {
        sampled_point->has_pose = true;
        sampled_point->position = upper.position;
        sampled_point->orientation_xyzw = canonicalizeQuaternionXyzw(upper.orientation_xyzw);
    }

    sampleArrayField(lower.has_twist, lower.twist, upper.has_twist, upper.twist, alpha, &sampled_point->has_twist, &sampled_point->twist);
    sampleArrayField(lower.has_body_twist,
                     lower.body_twist,
                     upper.has_body_twist,
                     upper.body_twist,
                     alpha,
                     &sampled_point->has_body_twist,
                     &sampled_point->body_twist);
    sampleArrayField(lower.has_acceleration,
                     lower.acceleration,
                     upper.has_acceleration,
                     upper.acceleration,
                     alpha,
                     &sampled_point->has_acceleration,
                     &sampled_point->acceleration);
    sampleArrayField(lower.has_body_acceleration,
                     lower.body_acceleration,
                     upper.has_body_acceleration,
                     upper.body_acceleration,
                     alpha,
                     &sampled_point->has_body_acceleration,
                     &sampled_point->body_acceleration);
    sampleArrayField(lower.has_wrench,
                     lower.wrench,
                     upper.has_wrench,
                     upper.wrench,
                     alpha,
                     &sampled_point->has_wrench,
                     &sampled_point->wrench);
    sampleArrayField(lower.has_joint_position,
                     lower.joint_position,
                     upper.has_joint_position,
                     upper.joint_position,
                     alpha,
                     &sampled_point->has_joint_position,
                     &sampled_point->joint_position);
    sampleArrayField(lower.has_joint_velocity,
                     lower.joint_velocity,
                     upper.has_joint_velocity,
                     upper.joint_velocity,
                     alpha,
                     &sampled_point->has_joint_velocity,
                     &sampled_point->joint_velocity);
}

}   // namespace

BaseController::BaseController(std::string expected_control_mode)
    : expected_control_mode_(std::move(expected_control_mode))
{
    reference_buffer_.writeFromNonRT(ReferenceCommand{});
    debug_buffer_.writeFromNonRT(DebugSnapshot{});
}

bool BaseController::init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& node_handle)
{
    std::string arm_id;
    if (!node_handle.getParam("arm_id", arm_id)) {
        ROS_ERROR_STREAM(controllerName() << ": missing required parameter `arm_id`");
        return false;
    }
    arm_id_ = arm_id;

    std::vector<std::string> joint_names;
    if (!node_handle.getParam("joint_names", joint_names) || joint_names.size() != 7) {
        ROS_ERROR_STREAM(controllerName() << ": expected 7 `joint_names` entries");
        return false;
    }

    node_handle.param<std::string>("reference_topic", reference_topic_, "/on_orbit/reference");
    node_handle.param<std::string>("reference_pose_frame_id", reference_pose_frame_id_, arm_id_ + "_link0");
    node_handle.param<std::string>("shared_debug_topic", shared_debug_topic_, "/on_orbit/controller_debug/state");
    node_handle.param<std::string>("shared_active_reference_pose_topic",
                                   shared_active_reference_pose_topic_,
                                   "/on_orbit/controller_debug/active_reference_pose");
    node_handle.param("command_timeout", command_timeout_, 0.25);
    node_handle.param("max_joint_velocity", max_joint_velocity_, 0.5);
    node_handle.param("joint_velocity_feedback_gain", joint_velocity_feedback_gain_, 25.0);
    node_handle.param("max_delta_torque", max_delta_torque_, 1.0);
    node_handle.param("external_wrench_bias_enabled", external_wrench_bias_enabled_, true);
    node_handle.param("external_wrench_bias_samples", external_wrench_bias_samples_, 300);
    node_handle.param("debug_enabled", debug_enabled_, true);
    node_handle.param("debug_publish_rate", debug_publish_rate_, 10.0);
    if (external_wrench_bias_samples_ < 0) {
        ROS_WARN_STREAM(controllerName() << ": invalid external_wrench_bias_samples="
                                         << external_wrench_bias_samples_ << ", fallback to 50");
        external_wrench_bias_samples_ = 50;
    }

    tuning_ = defaultTuning();
    node_handle.param(
        "no_reference_joint_stiffness", tuning_.no_reference_joint_stiffness, tuning_.no_reference_joint_stiffness);
    node_handle.param(
        "no_reference_joint_damping", tuning_.no_reference_joint_damping, tuning_.no_reference_joint_damping);

    std::vector<double> homepos;
    if (node_handle.getParam("homepos", homepos)) {
        if (homepos.empty()) {
            has_configured_home_joint_position_ = false;
            ROS_INFO_STREAM(controllerName() << ": `homepos` is empty, falling back to startup joint posture for nullspace target");
        }
        else if (homepos.size() != control::kJointDof) {
            ROS_ERROR_STREAM(controllerName() << ": expected `homepos` to contain " << control::kJointDof
                                              << " values, got " << homepos.size());
            return false;
        }
        else {
            for (std::size_t i = 0; i < control::kJointDof; ++i) {
                configured_home_joint_position_[static_cast<Eigen::Index>(i)] = homepos[i];
            }
            has_configured_home_joint_position_ = true;
            ROS_INFO_STREAM(controllerName() << ": loaded nullspace home posture from `homepos` = "
                                             << configured_home_joint_position_.transpose());
        }
    }
    else {
        has_configured_home_joint_position_ = false;
    }

    auto* model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
    if (model_interface == nullptr) {
        ROS_ERROR_STREAM(controllerName() << ": FrankaModelInterface is unavailable");
        return false;
    }

    auto* state_interface = robot_hw->get<franka_hw::FrankaStateInterface>();
    if (state_interface == nullptr) {
        ROS_ERROR_STREAM(controllerName() << ": FrankaStateInterface is unavailable");
        return false;
    }

    auto* effort_joint_interface = robot_hw->get<hardware_interface::EffortJointInterface>();
    if (effort_joint_interface == nullptr) {
        ROS_ERROR_STREAM(controllerName() << ": EffortJointInterface is unavailable");
        return false;
    }

    try {
        model_handle_ = std::make_unique<franka_hw::FrankaModelHandle>(model_interface->getHandle(arm_id + "_model"));
    }
    catch (const hardware_interface::HardwareInterfaceException& ex) {
        ROS_ERROR_STREAM(controllerName() << ": failed to acquire Franka model handle: " << ex.what());
        return false;
    }

    try {
        state_handle_ = std::make_unique<franka_hw::FrankaStateHandle>(state_interface->getHandle(arm_id + "_robot"));
    }
    catch (const hardware_interface::HardwareInterfaceException& ex) {
        ROS_ERROR_STREAM(controllerName() << ": failed to acquire Franka state handle: " << ex.what());
        return false;
    }

    joint_handles_.clear();
    joint_handles_.reserve(joint_names.size());
    for (const auto& joint_name : joint_names) {
        try {
            joint_handles_.push_back(effort_joint_interface->getHandle(joint_name));
        }
        catch (const hardware_interface::HardwareInterfaceException& ex) {
            ROS_ERROR_STREAM(controllerName()
                             << ": failed to acquire joint handle `" << joint_name << "`: " << ex.what());
            return false;
        }
    }

    reference_sub_ = node_handle.subscribe(
        reference_topic_, 1, &BaseController::referenceCallback, this, ros::TransportHints().reliable().tcpNoDelay());

    if (debug_enabled_) {
        if (debug_publish_rate_ <= 0.0) {
            ROS_WARN_STREAM(controllerName()
                            << ": invalid debug_publish_rate=" << debug_publish_rate_ << ", fallback to 10 Hz");
            debug_publish_rate_ = 10.0;
        }
        debug_snapshot_interval_ = 1.0 / debug_publish_rate_;
        if (!shared_debug_topic_.empty()) {
            shared_debug_pub_ = node_handle.advertise<on_orbit_msgs::ControllerDebug>(shared_debug_topic_, 5, true);
        }
        active_reference_pose_pub_ = node_handle.advertise<geometry_msgs::PoseStamped>("debug/active_reference_pose", 5);
        if (!shared_active_reference_pose_topic_.empty()) {
            shared_active_reference_pose_pub_ =
                node_handle.advertise<geometry_msgs::PoseStamped>(shared_active_reference_pose_topic_, 5);
        }
        debug_timer_ =
            node_handle.createTimer(ros::Duration(1.0 / debug_publish_rate_), &BaseController::publishDebug, this);
        if (!shared_debug_topic_.empty()) {
            ROS_INFO_STREAM(controllerName() << ": shared debug topic " << node_handle.resolveName(shared_debug_topic_)
                                             << " @ " << debug_publish_rate_ << " Hz");
        }
        ROS_INFO_STREAM(controllerName() << ": active reference pose topic "
                                         << node_handle.resolveName("debug/active_reference_pose"));
        if (!shared_active_reference_pose_topic_.empty()) {
            ROS_INFO_STREAM(controllerName() << ": shared active reference pose topic "
                                             << node_handle.resolveName(shared_active_reference_pose_topic_));
        }
    }

    ROS_INFO_STREAM(controllerName() << ": listening for trajectories on " << reference_topic_
                                     << " and accepting control_mode=" << expected_control_mode_);

    if (!configureCollisionBehavior(node_handle)) {
        return false;
    }

    pinocchio_comparison_logger_ = std::make_unique<PinocchioComparisonLogger>();
    pinocchio_comparison_logger_->configure(node_handle, controllerName(), arm_id_);

    return true;
}

void BaseController::starting(const ros::Time& /*time*/)
{
    const franka::RobotState       initial_state = state_handle_->getRobotState();
    const control::FrankaModelData model_data    = math::buildModelData(initial_state, *model_handle_);
    had_active_reference_last_cycle_             = false;
    resetExternalWrenchState();
    onStarting(initial_state);

    for (size_t i = 0; i < joint_handles_.size(); ++i) {
        joint_handles_[i].setCommand(model_data.coriolis[static_cast<Eigen::Index>(i)]);
    }

    if (debug_enabled_) {
        DebugSnapshot snapshot;
        snapshot.stamp = ros::Time::now();
        debug_buffer_.writeFromNonRT(snapshot);
        last_debug_snapshot_time_ = ros::Time(0);
    }

    if (pinocchio_comparison_logger_ != nullptr) {
        pinocchio_comparison_logger_->start();
    }

    // initital_joint_position = math::vectorToArray7(model_data.q);
}

void BaseController::update(const ros::Time& time, const ros::Duration& period)
{
    const franka::RobotState       robot_state = state_handle_->getRobotState();
    const control::FrankaModelData model_data  = math::buildModelData(robot_state, *model_handle_);
    current_external_wrench_ = estimateExternalWrench(model_data);
    current_contact_alpha_ =
        math::computeContactAlpha(current_external_wrench_, tuning().contact_alpha_gain, tuning().contact_alpha_limit);
    CommandOutput                  command_output;
    const ReferenceCommand*        reference    = reference_buffer_.readFromRT();
    ReferencePointCommand          sampled_point;
    const ReferencePointCommand*   active_point = nullptr;

    const bool has_trajectory =
        reference != nullptr && reference->valid && !reference->stamp.isZero() && !reference->points.empty();
    const bool mode_matches =
        has_trajectory && (reference->control_mode.empty() || acceptsControlMode(reference->control_mode));

    if (mode_matches && sampleReferencePoint(*reference, time, &sampled_point)) {
        active_point = &sampled_point;
        if (active_point != nullptr) {
            updateCommand(time, period, model_data, *reference, *active_point, &command_output);
        }
    }

    const bool has_active_reference = active_point != nullptr;
    if (!has_active_reference) {
        if (!no_reference_hold_initialized_) {
            no_reference_hold_joint_position_ = startup_joint_position_;
            no_reference_hold_initialized_    = true;
        }
        else if (had_active_reference_last_cycle_) {
            no_reference_hold_joint_position_ = model_data.q;
        }
        writeNoReferenceHoldCommand(model_data, &command_output);
    }
    had_active_reference_last_cycle_ = has_active_reference;

    const control::Vector7d desired_joint_velocity =
        math::clampJointVelocity(command_output.desired_joint_velocity, max_joint_velocity_);
    const control::Vector7d desired_joint_torque =
        command_output.use_direct_torque
            ? command_output.desired_joint_torque
            : math::buildVelocityTrackingTorque(model_data, desired_joint_velocity, joint_velocity_feedback_gain_);
    const control::Vector7d commanded_joint_torque =
        math::saturateTorqueRate(desired_joint_torque, model_data.tau_commanded, max_delta_torque_);

    if (pinocchio_comparison_logger_ != nullptr) {
        pinocchio_comparison_logger_->update(time, model_data, robot_state);
    }

    for (size_t i = 0; i < joint_handles_.size(); ++i) {
        joint_handles_[i].setCommand(commanded_joint_torque[static_cast<Eigen::Index>(i)]);
    }   // 下发的命令 fci侧会做重力补偿以及摩擦补偿，所以这里不应计算重力项

    const bool should_update_debug_snapshot =
        debug_enabled_ && (last_debug_snapshot_time_.isZero() ||
                           std::max(0.0, (time - last_debug_snapshot_time_).toSec()) >= debug_snapshot_interval_);
    if (should_update_debug_snapshot) {
        DebugSnapshot snapshot;
        snapshot.stamp                   = time;
        snapshot.has_trajectory          = has_trajectory;
        snapshot.mode_matches            = mode_matches;
        snapshot.has_active_point        = active_point != nullptr;
        snapshot.reference_age           = has_trajectory ? std::max(0.0, (time - reference->stamp).toSec()) : 0.0;
        snapshot.last_point_time         = has_trajectory ? reference->points.back().time_from_start.toSec() : 0.0;
        snapshot.hold_last_point         = has_trajectory ? reference->hold_last_point : false;
        snapshot.command_velocity_norm   = desired_joint_velocity.norm();
        snapshot.command_torque_norm     = commanded_joint_torque.norm();
        snapshot.desired_joint_velocity  = math::vectorToArray(desired_joint_velocity);
        snapshot.commanded_joint_torque  = math::vectorToArray(commanded_joint_torque);
        snapshot.has_contact_wrench      = true;
        snapshot.contact_wrench          = math::vectorToArray(current_external_wrench_);
        snapshot.has_raw_eef_force       = true;
        snapshot.raw_eef_force           = math::vectorToArray(current_raw_external_wrench_);
        snapshot.has_contact_alpha       = true;
        snapshot.contact_alpha           = current_contact_alpha_;
        snapshot.has_hqp_solver_state    = command_output.has_hqp_solver_state;
        snapshot.hqp_solver_available    = command_output.hqp_solver_available;
        snapshot.hqp_solve_status        = command_output.hqp_solve_status;
        snapshot.hqp_solve_status_text   = command_output.hqp_solve_status_text;
        snapshot.hqp_degraded            = command_output.hqp_degraded;
        snapshot.hqp_level0_qp_status    = command_output.hqp_level0_qp_status;
        snapshot.hqp_level1_qp_status    = command_output.hqp_level1_qp_status;
        snapshot.measured_joint_velocity = math::vectorToArray(model_data.dq);
        snapshot.measured_joint_torque_external = math::vectorToArray(model_data.tau_ext);
        snapshot.has_measured_pose = true;
        snapshot.measured_position = {model_data.position.x(), model_data.position.y(), model_data.position.z()};
        snapshot.measured_orientation_xyzw = {
            model_data.orientation.x(),
            model_data.orientation.y(),
            model_data.orientation.z(),
            model_data.orientation.w(),
        };

        if (active_point != nullptr) {
            snapshot.sample_time_from_start       = active_point->time_from_start.toSec();
            snapshot.has_joint_velocity_reference = active_point->has_joint_velocity;
            snapshot.has_pose_reference           = active_point->has_pose;
            snapshot.has_twist_reference          = active_point->has_twist || active_point->has_body_twist;
            if (active_point->has_pose) {
                snapshot.reference_position         = active_point->position;
                snapshot.reference_orientation_xyzw = active_point->orientation_xyzw;

                const control::CartesianReference cartesian_reference = buildCartesianReference(*active_point);
                const control::Vector6d            pose_error = computeSharedDebugPoseError(model_data, cartesian_reference);
                snapshot.has_pose_error = true;
                snapshot.position_error = {pose_error.x(), pose_error.y(), pose_error.z()};
                snapshot.orientation_error_axis_angle = {
                    pose_error[3],
                    pose_error[4],
                    pose_error[5],
                };
                snapshot.position_error_norm    = pose_error.head<3>().norm();
                snapshot.orientation_error_norm = pose_error.tail<3>().norm();
            }
        }

        debug_buffer_.writeFromNonRT(snapshot);
        last_debug_snapshot_time_ = time;
    }
}

void BaseController::onStarting(const franka::RobotState& initial_state)
{
    initializeJointPostureTargets(Eigen::Map<const control::Vector7d>(initial_state.q.data()));
}

void BaseController::initializeJointPostureTargets(const control::Vector7d& startup_joint_position)
{
    startup_joint_position_           = startup_joint_position;
    no_reference_hold_joint_position_ = startup_joint_position_;
    no_reference_hold_initialized_    = true;

    ROS_INFO_STREAM(controllerName() << ": startup joint posture = " << startup_joint_position_.transpose());

    if (has_configured_home_joint_position_) {
        nullspace_target_joint_position_ = configured_home_joint_position_;
        ROS_INFO_STREAM(controllerName() << ": using configured homepos for nullspace target = "
                                         << nullspace_target_joint_position_.transpose());
        return;
    }

    nullspace_target_joint_position_ = startup_joint_position_;
    ROS_INFO_STREAM(controllerName() << ": using startup joint posture for nullspace target = "
                                     << nullspace_target_joint_position_.transpose());
}

void BaseController::stopping(const ros::Time& /*time*/)
{
    if (pinocchio_comparison_logger_ != nullptr) {
        pinocchio_comparison_logger_->stop();
    }
}

void BaseController::updateCommand(const ros::Time& /*time*/, const ros::Duration& /*period*/,
                                   const control::FrankaModelData& /*model_data*/,
                                   const ReferenceCommand& /*reference*/, const ReferencePointCommand& active_point,
                                   CommandOutput* command_output)
{
    if (command_output == nullptr || !active_point.has_joint_velocity) {
        return;
    }

    command_output->desired_joint_velocity = math::arrayToVector7(active_point.joint_velocity);
}

control::CartesianReference BaseController::buildCartesianReference(const ReferencePointCommand& active_point) const
{
    control::CartesianReference reference;
    reference.has_pose              = active_point.has_pose;
    reference.has_twist             = active_point.has_twist;
    reference.has_body_twist        = active_point.has_body_twist;
    reference.has_acceleration      = active_point.has_acceleration;
    reference.has_body_acceleration = active_point.has_body_acceleration;
    reference.has_wrench            = active_point.has_wrench;
    reference.has_joint_position    = active_point.has_joint_position;

    reference.position = Eigen::Vector3d(active_point.position[0], active_point.position[1], active_point.position[2]);
    reference.orientation       = math::normalizedQuaternion(active_point.orientation_xyzw[0],
                                                       active_point.orientation_xyzw[1],
                                                       active_point.orientation_xyzw[2],
                                                       active_point.orientation_xyzw[3]);
    reference.twist             = math::arrayToVector6(active_point.twist);
    reference.body_twist        = math::arrayToVector6(active_point.body_twist);
    reference.acceleration      = math::arrayToVector6(active_point.acceleration);
    reference.body_acceleration = math::arrayToVector6(active_point.body_acceleration);
    reference.wrench            = math::arrayToVector6(active_point.wrench);
    reference.joint_position    = math::arrayToVector7(active_point.joint_position);

    return reference;
}

void BaseController::loadSharedTrackingTuning(ros::NodeHandle& node_handle)
{
    ControllerTuning& tuning = mutableTuning();
    double translational_stiffness_legacy = tuning.translational_stiffness_xy;
    node_handle.param("translational_stiffness", translational_stiffness_legacy, translational_stiffness_legacy);
    node_handle.param(
        "translational_stiffness_xy", tuning.translational_stiffness_xy, translational_stiffness_legacy);
    node_handle.param(
        "translational_stiffness_z", tuning.translational_stiffness_z, translational_stiffness_legacy);
    node_handle.param("rotational_stiffness", tuning.rotational_stiffness, tuning.rotational_stiffness);
    node_handle.param("translational_damping", tuning.translational_damping, tuning.translational_damping);
    node_handle.param("rotational_damping", tuning.rotational_damping, tuning.rotational_damping);
    node_handle.param("nullspace_damping", tuning.nullspace_damping, tuning.nullspace_damping);
    node_handle.param("nullspace_stiffness", tuning.nullspace_stiffness, tuning.nullspace_stiffness);
    node_handle.param("pseudoinverse_damping", tuning.pseudoinverse_damping, tuning.pseudoinverse_damping);
    node_handle.param(
        "translational_integral_limit", tuning.translational_integral_limit, tuning.translational_integral_limit);
    node_handle.param("rotational_integral_limit", tuning.rotational_integral_limit, tuning.rotational_integral_limit);
    node_handle.param("translational_integral_gain", tuning.translational_integral_gain, tuning.translational_integral_gain);
    node_handle.param("rotational_integral_gain", tuning.rotational_integral_gain, tuning.rotational_integral_gain);
    node_handle.param("contact_alpha_gain", tuning.contact_alpha_gain, tuning.contact_alpha_gain);
    node_handle.param("contact_alpha_limit", tuning.contact_alpha_limit, tuning.contact_alpha_limit);
    node_handle.param("external_force_filter_alpha", tuning.external_force_filter_alpha, tuning.external_force_filter_alpha);
    if (tuning.external_force_filter_alpha < 0.0 || tuning.external_force_filter_alpha > 1.0) {
        ROS_WARN_STREAM(controllerName() << ": external_force_filter_alpha should be in [0, 1], clamping");
        tuning.external_force_filter_alpha = std::max(0.0, std::min(tuning.external_force_filter_alpha, 1.0));
    }
}

Eigen::Vector3d BaseController::translationalStiffnessVector() const
{
    return Eigen::Vector3d(tuning_.translational_stiffness_xy,
                           tuning_.translational_stiffness_xy,
                           tuning_.translational_stiffness_z);
}

control::VelocityProjectionConfig BaseController::projectionConfig() const
{
    control::VelocityProjectionConfig config;
    config.pseudoinverse_damping = tuning_.pseudoinverse_damping;
    config.nullspace_damping     = tuning_.nullspace_damping;
    config.nullspace_stiffness   = tuning_.nullspace_stiffness;
    return config;
}

control::Vector6d BaseController::estimateExternalWrench(const control::FrankaModelData& model_data)
{
    const control::Vector6d raw_wrench =
        math::estimateCartesianWrench(model_data.jacobian, model_data.tau_ext, tuning_.pseudoinverse_damping);
    current_raw_external_wrench_ = raw_wrench;
    control::Vector6d corrected_wrench = raw_wrench;

    if (external_wrench_bias_enabled_ && external_wrench_bias_samples_ > 0) {
        if (!external_wrench_bias_initialized_) {
            external_wrench_bias_sum_ += raw_wrench;
            ++external_wrench_bias_sample_count_;

            if (external_wrench_bias_sample_count_ >= external_wrench_bias_samples_) {
                external_wrench_bias_ = external_wrench_bias_sum_ /
                                        static_cast<double>(std::max(external_wrench_bias_sample_count_, 1));
                external_wrench_bias_initialized_ = true;
                ROS_INFO_STREAM(controllerName() << ": calibrated external wrench bias = "
                                                 << external_wrench_bias_.transpose());
            }
        }

        corrected_wrench -= external_wrench_bias_;
    }

    if (!external_wrench_filter_initialized_) {
        filtered_external_wrench_prev_    = corrected_wrench;
        external_wrench_filter_initialized_ = true;
        return corrected_wrench;
    }

    const double alpha = std::max(0.0, std::min(tuning_.external_force_filter_alpha, 1.0));
    const control::Vector6d filtered_wrench =
        alpha * corrected_wrench + (1.0 - alpha) * filtered_external_wrench_prev_;
    filtered_external_wrench_prev_ = filtered_wrench;
    return filtered_wrench;
}

const control::Vector6d& BaseController::externalWrench() const
{
    return current_external_wrench_;
}

double BaseController::contactAlpha() const
{
    return current_contact_alpha_;
}

void BaseController::writeJointVelocityCommand(const control::Vector7d& command, CommandOutput* command_output) const
{
    if (command_output == nullptr) {
        return;
    }
    command_output->desired_joint_velocity = command;
}

void BaseController::writeNoReferenceHoldCommand(const control::FrankaModelData& model_data,
                                                 CommandOutput*                  command_output) const
{
    if (command_output == nullptr || !no_reference_hold_initialized_) {
        return;
    }

    const control::Vector7d posture_error = no_reference_hold_joint_position_ - model_data.q;
    const control::Vector7d velocity_error = -model_data.dq;
    command_output->desired_joint_torque = model_data.coriolis +
                                           tuning_.no_reference_joint_stiffness * posture_error +
                                           tuning_.no_reference_joint_damping * velocity_error;
    command_output->use_direct_torque = true;
}

bool BaseController::hasCartesianReference(const ReferencePointCommand& active_point) const
{
    return active_point.has_pose || active_point.has_twist || active_point.has_body_twist ||
           active_point.has_acceleration || active_point.has_body_acceleration || active_point.has_wrench;
}

BaseController::ControllerTuning& BaseController::mutableTuning()
{
    return tuning_;
}

const BaseController::ControllerTuning& BaseController::tuning() const
{
    return tuning_;
}

const franka_hw::FrankaModelHandle& BaseController::modelHandle() const
{
    return *model_handle_;
}

bool BaseController::sampleReferencePoint(const ReferenceCommand& reference,
                                          const ros::Time&        time,
                                          ReferencePointCommand*  sampled_point) const
{
    if (sampled_point == nullptr || reference.points.empty()) {
        return false;
    }

    if (reference.stamp.isZero()) {
        copySampledReferencePoint(reference.points.front(), ros::Duration(0.0), sampled_point);
        return true;
    }

    const ros::Duration elapsed = time - reference.stamp;
    if (elapsed.toSec() <= 0.0) {
        copySampledReferencePoint(reference.points.front(), ros::Duration(0.0), sampled_point);
        return true;
    }

    const ros::Duration last_point_time = reference.points.back().time_from_start;
    if (!reference.hold_last_point && elapsed > last_point_time + ros::Duration(command_timeout_)) {
        return false;
    }

    if (elapsed >= last_point_time) {
        copySampledReferencePoint(reference.points.back(), elapsed, sampled_point);
        return true;
    }

    const auto next_it = std::lower_bound(reference.points.begin(),
                                          reference.points.end(),
                                          elapsed,
                                          [](const ReferencePointCommand& point, const ros::Duration& query_time) {
                                              return point.time_from_start < query_time;
                                          });

    if (next_it == reference.points.begin()) {
        copySampledReferencePoint(*next_it, elapsed, sampled_point);
        return true;
    }

    if (next_it == reference.points.end()) {
        copySampledReferencePoint(reference.points.back(), elapsed, sampled_point);
        return true;
    }

    if (next_it->time_from_start == elapsed) {
        copySampledReferencePoint(*next_it, elapsed, sampled_point);
        return true;
    }

    const auto& upper_point = *next_it;
    const auto& lower_point = *(next_it - 1);
    const double interval = (upper_point.time_from_start - lower_point.time_from_start).toSec();
    if (interval <= 1e-9) {
        copySampledReferencePoint(lower_point, elapsed, sampled_point);
        return true;
    }

    const double alpha =
        std::max(0.0, std::min(1.0, (elapsed - lower_point.time_from_start).toSec() / interval));
    interpolateSampledReferencePoint(lower_point, upper_point, alpha, elapsed, sampled_point);
    return true;
}

void BaseController::referenceCallback(const on_orbit_msgs::ReferenceTrajectoryConstPtr& msg)
{
    ReferenceCommand command;
    command.stamp           = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
    command.source          = msg->source;
    command.control_mode    = msg->control_mode;
    command.trajectory_id   = msg->trajectory_id;
    command.hold_last_point = msg->hold_last_point;
    command.points.reserve(msg->points.size());

    for (const auto& msg_point : msg->points) {
        ReferencePointCommand point;
        point.time_from_start = msg_point.time_from_start;
        point.frame_id        = msg_point.frame_id;
        point.detail          = msg_point.detail;

        point.has_pose            = msg_point.has_pose;
        point.position[0]         = msg_point.pose.position.x;
        point.position[1]         = msg_point.pose.position.y;
        point.position[2]         = msg_point.pose.position.z;
        point.orientation_xyzw[0] = msg_point.pose.orientation.x;
        point.orientation_xyzw[1] = msg_point.pose.orientation.y;
        point.orientation_xyzw[2] = msg_point.pose.orientation.z;
        point.orientation_xyzw[3] = msg_point.pose.orientation.w;
        if (point.has_pose) {
            point.orientation_xyzw = canonicalizeQuaternionXyzw(point.orientation_xyzw);
        }

        point.has_twist = msg_point.has_twist;
        point.twist[0]  = msg_point.twist.linear.x;
        point.twist[1]  = msg_point.twist.linear.y;
        point.twist[2]  = msg_point.twist.linear.z;
        point.twist[3]  = msg_point.twist.angular.x;
        point.twist[4]  = msg_point.twist.angular.y;
        point.twist[5]  = msg_point.twist.angular.z;

        point.has_acceleration = msg_point.has_acceleration;
        point.acceleration[0]  = msg_point.acceleration.linear.x;
        point.acceleration[1]  = msg_point.acceleration.linear.y;
        point.acceleration[2]  = msg_point.acceleration.linear.z;
        point.acceleration[3]  = msg_point.acceleration.angular.x;
        point.acceleration[4]  = msg_point.acceleration.angular.y;
        point.acceleration[5]  = msg_point.acceleration.angular.z;

        point.has_body_twist = msg_point.has_body_twist;
        point.body_twist[0]  = msg_point.body_twist.linear.x;
        point.body_twist[1]  = msg_point.body_twist.linear.y;
        point.body_twist[2]  = msg_point.body_twist.linear.z;
        point.body_twist[3]  = msg_point.body_twist.angular.x;
        point.body_twist[4]  = msg_point.body_twist.angular.y;
        point.body_twist[5]  = msg_point.body_twist.angular.z;

        point.has_body_acceleration = msg_point.has_body_acceleration;
        point.body_acceleration[0]  = msg_point.body_acceleration.linear.x;
        point.body_acceleration[1]  = msg_point.body_acceleration.linear.y;
        point.body_acceleration[2]  = msg_point.body_acceleration.linear.z;
        point.body_acceleration[3]  = msg_point.body_acceleration.angular.x;
        point.body_acceleration[4]  = msg_point.body_acceleration.angular.y;
        point.body_acceleration[5]  = msg_point.body_acceleration.angular.z;

        point.has_wrench = msg_point.has_wrench;
        point.wrench[0]  = msg_point.wrench.force.x;
        point.wrench[1]  = msg_point.wrench.force.y;
        point.wrench[2]  = msg_point.wrench.force.z;
        point.wrench[3]  = msg_point.wrench.torque.x;
        point.wrench[4]  = msg_point.wrench.torque.y;
        point.wrench[5]  = msg_point.wrench.torque.z;

        point.has_joint_position = msg_point.has_joint_position;
        const size_t joint_position_count =
            std::min(point.joint_position.size(), msg_point.joint_position.position.size());
        for (size_t i = 0; i < joint_position_count; ++i) {
            point.joint_position[i] = msg_point.joint_position.position[i];
        }

        point.has_joint_velocity = msg_point.has_joint_velocity;
        const size_t joint_velocity_count =
            std::min(point.joint_velocity.size(), msg_point.joint_velocity.velocity.size());
        for (size_t i = 0; i < joint_velocity_count; ++i) {
            point.joint_velocity[i] = msg_point.joint_velocity.velocity[i];
        }

        command.points.push_back(point);
    }

    command.valid = !command.points.empty();
    reference_buffer_.writeFromNonRT(command);
}

bool BaseController::acceptsControlMode(const std::string& control_mode) const
{
    if (control_mode == expected_control_mode_) {
        return true;
    }

    if (expected_control_mode_ == "imp") {
        return control_mode == "safe_impedance" || control_mode == "impedance";
    }

    return false;
}

bool BaseController::configureCollisionBehavior(ros::NodeHandle& node_handle)
{
    bool configure_collision_behavior = false;
    node_handle.param("configure_collision_behavior", configure_collision_behavior, false);
    if (!configure_collision_behavior) {
        return true;
    }

    std::string collision_behavior_service = "/franka_control/set_full_collision_behavior";
    node_handle.param("collision_behavior_service", collision_behavior_service, collision_behavior_service);

    double collision_behavior_wait_timeout = 5.0;
    node_handle.param("collision_behavior_wait_timeout", collision_behavior_wait_timeout, 5.0);

    double collision_torque_threshold = 80.0;
    double collision_force_threshold = 80.0;
    node_handle.param("collision_torque_threshold", collision_torque_threshold, 80.0);
    node_handle.param("collision_force_threshold", collision_force_threshold, 80.0);

    if (collision_torque_threshold <= 0.0 || collision_force_threshold <= 0.0) {
        ROS_ERROR_STREAM(controllerName() << ": collision thresholds must be > 0"
                                          << " (torque=" << collision_torque_threshold
                                          << ", force=" << collision_force_threshold << ")");
        return false;
    }

    if (collision_torque_threshold >= 70.0 || collision_force_threshold >= 70.0) {
        ROS_WARN_STREAM(controllerName()
                        << ": very high collision thresholds requested"
                        << " (torque=" << collision_torque_threshold
                        << ", force=" << collision_force_threshold
                        << "). This can significantly weaken contact protection.");
    }

    ros::ServiceClient collision_client =
        node_handle.serviceClient<franka_msgs::SetFullCollisionBehavior>(collision_behavior_service);

    if (!collision_client.waitForExistence(ros::Duration(collision_behavior_wait_timeout))) {
        ROS_ERROR_STREAM(controllerName() << ": failed to find collision service `"
                                          << collision_behavior_service << "` within "
                                          << collision_behavior_wait_timeout << " s");
        return false;
    }

    franka_msgs::SetFullCollisionBehavior collision_srv;
    Eigen::Matrix<double, 7, 1> torque_thresholds = Eigen::Matrix<double, 7, 1>::Constant(collision_torque_threshold);
    Eigen::Matrix<double, 6, 1> force_thresholds = Eigen::Matrix<double, 6, 1>::Constant(collision_force_threshold);

    Eigen::Map<Eigen::Matrix<double, 7, 1>>(collision_srv.request.lower_torque_thresholds_acceleration.data()) =
        torque_thresholds;
    Eigen::Map<Eigen::Matrix<double, 7, 1>>(collision_srv.request.upper_torque_thresholds_acceleration.data()) =
        torque_thresholds;
    Eigen::Map<Eigen::Matrix<double, 7, 1>>(collision_srv.request.lower_torque_thresholds_nominal.data()) =
        torque_thresholds;
    Eigen::Map<Eigen::Matrix<double, 7, 1>>(collision_srv.request.upper_torque_thresholds_nominal.data()) =
        torque_thresholds;

    Eigen::Map<Eigen::Matrix<double, 6, 1>>(collision_srv.request.lower_force_thresholds_acceleration.data()) =
        force_thresholds;
    Eigen::Map<Eigen::Matrix<double, 6, 1>>(collision_srv.request.upper_force_thresholds_acceleration.data()) =
        force_thresholds;
    Eigen::Map<Eigen::Matrix<double, 6, 1>>(collision_srv.request.lower_force_thresholds_nominal.data()) =
        force_thresholds;
    Eigen::Map<Eigen::Matrix<double, 6, 1>>(collision_srv.request.upper_force_thresholds_nominal.data()) =
        force_thresholds;

    if (!collision_client.call(collision_srv)) {
        ROS_ERROR_STREAM(controllerName() << ": failed to call collision service `" << collision_behavior_service
                                          << "`");
        return false;
    }

    if (!collision_srv.response.success) {
        ROS_ERROR_STREAM(controllerName() << ": robot refused collision behavior update: "
                                          << collision_srv.response.error);
        return false;
    }

    ROS_WARN_STREAM(controllerName() << ": collision behavior configured via `" << collision_behavior_service
                                     << "` (torque=" << collision_torque_threshold
                                     << ", force=" << collision_force_threshold << ")");
    return true;
}

void BaseController::resetExternalWrenchState()
{
    external_wrench_bias_initialized_  = false;
    external_wrench_bias_sample_count_ = 0;
    external_wrench_bias_sum_.setZero();
    external_wrench_bias_.setZero();
    external_wrench_filter_initialized_ = false;
    current_raw_external_wrench_.setZero();
    filtered_external_wrench_prev_.setZero();
    current_external_wrench_.setZero();
    current_contact_alpha_ = 0.0;
}

void BaseController::publishDebug(const ros::TimerEvent& /*event*/)
{
    if (!debug_enabled_) {
        return;
    }

    const DebugSnapshot* snapshot = debug_buffer_.readFromNonRT();
    if (snapshot == nullptr) {
        return;
    }

    on_orbit_msgs::ControllerDebug msg;
    msg.header.stamp           = snapshot->stamp.isZero() ? ros::Time::now() : snapshot->stamp;
    msg.controller_name        = controllerName();
    msg.expected_mode          = expected_control_mode_;
    msg.has_trajectory         = snapshot->has_trajectory;
    msg.mode_matches           = snapshot->mode_matches;
    msg.has_active_point       = snapshot->has_active_point;
    msg.hold_last_point        = snapshot->hold_last_point;
    msg.reference_age          = snapshot->reference_age;
    msg.sample_time_from_start = snapshot->sample_time_from_start;
    msg.last_point_time        = snapshot->last_point_time;
    msg.command_timeout        = command_timeout_;
    msg.max_joint_velocity     = max_joint_velocity_;
    msg.max_delta_torque       = max_delta_torque_;
    msg.command_velocity_norm  = snapshot->command_velocity_norm;
    msg.command_torque_norm    = snapshot->command_torque_norm;

    for (size_t i = 0; i < snapshot->desired_joint_velocity.size(); ++i) {
        msg.desired_joint_velocity[i]         = snapshot->desired_joint_velocity[i];
        msg.commanded_joint_torque[i]         = snapshot->commanded_joint_torque[i];
        msg.measured_joint_velocity[i]        = snapshot->measured_joint_velocity[i];
        msg.measured_joint_torque_external[i] = snapshot->measured_joint_torque_external[i];
    }

    const ReferenceCommand* reference = reference_buffer_.readFromNonRT();
    if (reference != nullptr && reference->valid) {
        msg.received_mode        = reference->control_mode;
        msg.active_trajectory_id = reference->trajectory_id;
    }

    msg.has_reference_pose = snapshot->has_pose_reference;
    if (snapshot->has_pose_reference) {
        msg.reference_pose.position.x    = snapshot->reference_position[0];
        msg.reference_pose.position.y    = snapshot->reference_position[1];
        msg.reference_pose.position.z    = snapshot->reference_position[2];
        msg.reference_pose.orientation.x = snapshot->reference_orientation_xyzw[0];
        msg.reference_pose.orientation.y = snapshot->reference_orientation_xyzw[1];
        msg.reference_pose.orientation.z = snapshot->reference_orientation_xyzw[2];
        msg.reference_pose.orientation.w = snapshot->reference_orientation_xyzw[3];
    }

    msg.has_measured_pose = snapshot->has_measured_pose;
    if (snapshot->has_measured_pose) {
        msg.measured_pose.position.x    = snapshot->measured_position[0];
        msg.measured_pose.position.y    = snapshot->measured_position[1];
        msg.measured_pose.position.z    = snapshot->measured_position[2];
        msg.measured_pose.orientation.x = snapshot->measured_orientation_xyzw[0];
        msg.measured_pose.orientation.y = snapshot->measured_orientation_xyzw[1];
        msg.measured_pose.orientation.z = snapshot->measured_orientation_xyzw[2];
        msg.measured_pose.orientation.w = snapshot->measured_orientation_xyzw[3];
    }

    msg.has_pose_error          = snapshot->has_pose_error;
    msg.position_error_norm     = snapshot->position_error_norm;
    msg.orientation_error_norm  = snapshot->orientation_error_norm;
    for (size_t i = 0; i < snapshot->position_error.size(); ++i) {
        msg.position_error[i] = snapshot->position_error[i];
        msg.orientation_error_axis_angle[i] = snapshot->orientation_error_axis_angle[i];
    }
    msg.has_contact_wrench = snapshot->has_contact_wrench;
    for (size_t i = 0; i < snapshot->contact_wrench.size(); ++i) {
        msg.contact_wrench[i] = snapshot->contact_wrench[i];
        msg.raw_eef_force[i]  = snapshot->raw_eef_force[i];
    }
    msg.has_raw_eef_force = snapshot->has_raw_eef_force;
    msg.has_contact_alpha    = snapshot->has_contact_alpha;
    msg.contact_alpha        = snapshot->contact_alpha;
    msg.has_hqp_solver_state  = snapshot->has_hqp_solver_state;
    msg.hqp_solver_available  = snapshot->hqp_solver_available;
    msg.hqp_solve_status      = snapshot->hqp_solve_status;
    msg.hqp_solve_status_text = snapshot->hqp_solve_status_text;
    msg.hqp_degraded          = snapshot->hqp_degraded;
    msg.hqp_level0_qp_status  = snapshot->hqp_level0_qp_status;
    msg.hqp_level1_qp_status  = snapshot->hqp_level1_qp_status;

    if (snapshot->has_active_point && snapshot->has_pose_reference) {
        geometry_msgs::PoseStamped pose_msg;
        pose_msg.header.stamp = msg.header.stamp;
        pose_msg.header.frame_id = reference_pose_frame_id_;
        pose_msg.pose = msg.reference_pose;
        active_reference_pose_pub_.publish(pose_msg);
        if (shared_active_reference_pose_pub_) {
            shared_active_reference_pose_pub_.publish(pose_msg);
        }
    }

    if (!snapshot->has_trajectory) {
        msg.detail = "waiting_reference";
    }
    else if (!snapshot->mode_matches) {
        msg.detail = "control_mode_mismatch";
    }
    else if (!snapshot->has_active_point) {
        msg.detail = "active_point_unavailable";
    }
    else if (snapshot->has_joint_velocity_reference) {
        msg.detail = "tracking_joint_velocity";
    }
    else if (snapshot->has_pose_reference || snapshot->has_twist_reference) {
        msg.detail = "tracking_cartesian";
    }
    else {
        msg.detail = "tracking";
    }

    if (shared_debug_pub_) {
        shared_debug_pub_.publish(msg);
    }
}

}   // namespace on_orbit_control
