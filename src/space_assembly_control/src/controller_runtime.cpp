#include "space_assembly_control/controller_runtime.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <vector>

#include <ros/console.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/math_utils.h>
#include <space_assembly_common/ros_params.h>
#include <space_assembly_common/transformations.h>

namespace space_assembly_control {

namespace lie = space_assembly_common::lie_group;
namespace math_utils = space_assembly_common::math_utils;
namespace ros_params = space_assembly_common::ros_params;
namespace transformations = space_assembly_common::transformations;

namespace {

template <typename VectorType>
bool interpolateOptionalVector(bool has_start, const VectorType &start, bool has_end, const VectorType &end,
                               double alpha, VectorType *output) {
    if (has_start && has_end) {
        *output = (1.0 - alpha) * start + alpha * end;
        return true;
    }
    if (alpha < 0.5 && has_start) {
        *output = start;
        return true;
    }
    if (has_end) {
        *output = end;
        return true;
    }
    if (has_start) {
        *output = start;
        return true;
    }
    *output = VectorType::Zero();
    return false;
}

} // namespace

bool ControllerRuntime::init(ros::NodeHandle &node_handle,
                             const space_assembly_common::tcp_frame::TcpFrameConfig &tcp_frame) {
    tcp_frame_ = tcp_frame;

    ros::NodeHandle controller_nh(node_handle, "controller");
    ros::NodeHandle safety_nh(node_handle, "safety");
    ros::NodeHandle external_wrench_nh(node_handle, "external_wrench_feedback");

    controller_nh.param<std::string>("trajectory_topic", trajectory_topic_, trajectory_topic_);
    controller_nh.param<std::string>("status_topic", status_topic_, status_topic_);
    controller_nh.param("command_timeout", command_timeout_, command_timeout_);
    controller_nh.param("status_publish_rate", status_publish_rate_, status_publish_rate_);
    controller_nh.param("no_reference_joint_stiffness", no_reference_joint_stiffness_, no_reference_joint_stiffness_);
    controller_nh.param("no_reference_joint_damping", no_reference_joint_damping_, no_reference_joint_damping_);

    std::vector<double> home_position_values;
    if (controller_nh.getParam("homepos", home_position_values)) {
        if (home_position_values.size() != math::kJointDof) {
            ROS_ERROR_STREAM("ControllerRuntime: controller/homepos must contain " << math::kJointDof << " values");
            return false;
        }
        for (std::size_t index = 0; index < math::kJointDof; ++index) {
            home_joint_position_[static_cast<Eigen::Index>(index)] = home_position_values[index];
        }
        if (!home_joint_position_.allFinite()) {
            ROS_ERROR_STREAM("ControllerRuntime: controller/homepos contains non-finite values");
            return false;
        }
        has_home_joint_position_ = true;
    }

    safety_nh.param("max_position_error", max_position_error_, max_position_error_);
    safety_nh.param("max_orientation_error", max_orientation_error_, max_orientation_error_);
    external_wrench_nh.param("enabled", external_wrench_feedback_enabled_, external_wrench_feedback_enabled_);
    external_wrench_nh.param<std::string>("topic", external_wrench_topic_, external_wrench_topic_);
    external_wrench_nh.param("timeout", external_wrench_timeout_, external_wrench_timeout_);

    if (!ros_params::readVector6Param(external_wrench_nh, "scale", math_utils::taskVector(1.0, 1.0),
                                      &external_wrench_scale_) ||
        !ros_params::readVector6Param(external_wrench_nh, "max_abs", math_utils::taskVector(50.0, 5.0),
                                      &external_wrench_max_abs_)) {
        return false;
    }

    status_publish_rate_ = std::max(1.0, status_publish_rate_);
    if (no_reference_joint_stiffness_ < 0.0 || no_reference_joint_damping_ < 0.0) {
        ROS_ERROR_STREAM("ControllerRuntime: no_reference_joint_stiffness/damping "
                         "must be non-negative");
        return false;
    }
    if (external_wrench_feedback_enabled_ && external_wrench_topic_.empty()) {
        ROS_ERROR_STREAM("ControllerRuntime: external_wrench_feedback/topic must "
                         "not be empty when feedback is enabled");
        return false;
    }
    if (external_wrench_timeout_ < 0.0) {
        ROS_ERROR_STREAM("ControllerRuntime: external_wrench_feedback/timeout must "
                         "be non-negative");
        return false;
    }
    for (Eigen::Index index = 0; index < external_wrench_max_abs_.size(); ++index) {
        if (external_wrench_max_abs_[index] < 0.0) {
            ROS_ERROR_STREAM("ControllerRuntime: external_wrench_feedback/max_abs "
                             "values must be non-negative");
            return false;
        }
    }

    trajectory_buffer_.writeFromNonRT(TrajectoryCommand{});
    trajectory_subscriber_ = node_handle.subscribe(trajectory_topic_, 1, &ControllerRuntime::trajectoryCallback, this,
                                                   ros::TransportHints().reliable().tcpNoDelay());
    external_wrench_buffer_.writeFromNonRT(ExternalWrenchSample{});
    if (external_wrench_feedback_enabled_) {
        external_wrench_subscriber_ =
            node_handle.subscribe(external_wrench_topic_, 1, &ControllerRuntime::externalWrenchCallback, this,
                                  ros::TransportHints().reliable().tcpNoDelay());
    }
    status_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<space_assembly_msgs::ControllerStatus>>(
        node_handle, status_topic_, 1);

    return true;
}

void ControllerRuntime::starting(const ros::Time &time, const math::ModelData &model_data) {
    startup_joint_position_ = model_data.q;
    if (!has_home_joint_position_) {
        home_joint_position_ = startup_joint_position_;
    }
    no_reference_hold_joint_position_ = startup_joint_position_;
    startup_transform_ = model_data.transform;
    no_reference_hold_initialized_ = true;
    had_active_reference_last_cycle_ = false;
    last_status_publish_time_ = time;
}

void ControllerRuntime::trajectoryCallback(const space_assembly_msgs::ReferenceTrajectoryConstPtr &message) {
    TrajectoryCommand command;
    command.valid = true;
    command.stamp = message->header.stamp.isZero() ? ros::Time::now() : message->header.stamp;
    command.hold_last_point = message->hold_last_point;
    command.points.reserve(message->points.size());

    double previous_time = -1.0e-9;
    for (const auto &message_point : message->points) {
        const double point_time = message_point.time_from_start.toSec();
        if (point_time < -1.0e-9) {
            ROS_WARN_STREAM("ControllerRuntime: rejected trajectory `" << message->trajectory_id
                                                                       << "` because a point has negative time");
            trajectory_buffer_.writeFromNonRT(TrajectoryCommand{});
            return;
        }
        if (point_time + 1.0e-9 < previous_time) {
            ROS_WARN_STREAM("ControllerRuntime: rejected trajectory `" << message->trajectory_id
                                                                       << "` because point times are not sorted");
            trajectory_buffer_.writeFromNonRT(TrajectoryCommand{});
            return;
        }
        previous_time = point_time;

        TrajectoryPoint point;
        point.time_from_start = ros::Duration(std::max(0.0, point_time));
        point.has_pose = message_point.has_pose;
        if (point.has_pose) {
            point.transform = transformations::transformFromPose(message_point.pose);
        }
        point.has_body_twist = message_point.has_body_twist;
        if (point.has_body_twist) {
            point.body_twist = transformations::vectorFromTwist(message_point.body_twist);
        }
        point.has_body_acceleration = message_point.has_body_acceleration;
        if (point.has_body_acceleration) {
            point.body_acceleration = transformations::vectorFromAccel(message_point.body_acceleration);
        }
        point.has_twist = message_point.has_twist;
        if (point.has_twist) {
            point.twist = transformations::vectorFromTwist(message_point.twist);
        }
        point.has_acceleration = message_point.has_acceleration;
        if (point.has_acceleration) {
            point.acceleration = transformations::vectorFromAccel(message_point.acceleration);
        }
        point.has_external_wrench = message_point.has_wrench;
        if (point.has_external_wrench) {
            point.external_wrench = transformations::vectorFromWrench(message_point.wrench);
        }
        point.has_q_nominal = message_point.has_joint_position;
        if (point.has_q_nominal) {
            if (message_point.joint_position.position.size() < math::kJointDof) {
                ROS_WARN_STREAM("ControllerRuntime: rejected trajectory `"
                                << message->trajectory_id << "` because joint_position has "
                                << message_point.joint_position.position.size() << " values");
                trajectory_buffer_.writeFromNonRT(TrajectoryCommand{});
                return;
            }
            for (std::size_t index = 0; index < math::kJointDof; ++index) {
                point.q_nominal[static_cast<Eigen::Index>(index)] = message_point.joint_position.position[index];
            }
        }
        command.points.push_back(point);
    }

    if (command.points.empty()) {
        ROS_WARN_STREAM("ControllerRuntime: rejected empty trajectory `" << message->trajectory_id << "`");
        trajectory_buffer_.writeFromNonRT(TrajectoryCommand{});
        return;
    }

    trajectory_buffer_.writeFromNonRT(command);
    ROS_INFO_STREAM("ControllerRuntime: received trajectory `" << message->trajectory_id << "` from `"
                                                               << message->source << "` with " << command.points.size()
                                                               << " points");
}

void ControllerRuntime::externalWrenchCallback(const geometry_msgs::WrenchStampedConstPtr &message) {
    if (message == nullptr) {
        return;
    }

    if (!message->header.frame_id.empty() && message->header.frame_id != tcp_frame_.frame_id) {
        ROS_WARN_THROTTLE(1.0,
                          "ControllerRuntime: ignored external wrench in frame "
                          "`%s`; expected `%s`",
                          message->header.frame_id.c_str(), tcp_frame_.frame_id.c_str());
        return;
    }

    ExternalWrenchSample sample;
    sample.valid = true;
    sample.stamp = message->header.stamp.isZero() ? ros::Time::now() : message->header.stamp;
    sample.wrench = transformations::vectorFromWrench(message->wrench).cwiseProduct(external_wrench_scale_);
    sample.wrench = math_utils::clampAbs(sample.wrench, external_wrench_max_abs_);

    if (!sample.wrench.allFinite()) {
        ROS_WARN_THROTTLE(1.0, "ControllerRuntime: ignored non-finite external wrench feedback");
        return;
    }

    external_wrench_buffer_.writeFromNonRT(sample);
}

bool ControllerRuntime::sampleTrajectory(const TrajectoryCommand &trajectory, const ros::Time &time,
                                         TrajectoryPoint *sample) const {
    if (!trajectory.valid || trajectory.points.empty() || sample == nullptr) {
        return false;
    }

    const double elapsed = std::max(0.0, (time - trajectory.stamp).toSec());
    const auto &points = trajectory.points;
    const double first_time = points.front().time_from_start.toSec();
    const double last_time = points.back().time_from_start.toSec();

    if (elapsed <= first_time) {
        *sample = points.front();
        return true;
    }
    if (elapsed >= last_time) {
        const double age_after_end = elapsed - last_time;
        if (!trajectory.hold_last_point && (command_timeout_ <= 0.0 || age_after_end > command_timeout_)) {
            return false;
        }
        *sample = points.back();
        return true;
    }

    const auto upper =
        std::lower_bound(points.begin(), points.end(), elapsed, [](const TrajectoryPoint &point, double seconds) {
            return point.time_from_start.toSec() < seconds;
        });
    if (upper == points.begin()) {
        *sample = *upper;
        return true;
    }
    if (upper == points.end()) {
        *sample = points.back();
        return true;
    }

    const auto lower = std::prev(upper);
    const double lower_time = lower->time_from_start.toSec();
    const double upper_time = upper->time_from_start.toSec();
    const double alpha = (upper_time - lower_time > 1.0e-9) ? (elapsed - lower_time) / (upper_time - lower_time) : 1.0;

    sample->time_from_start = ros::Duration(elapsed);
    sample->has_pose = lower->has_pose && upper->has_pose;
    if (sample->has_pose) {
        sample->transform = transformations::interpolateTransform(lower->transform, upper->transform, alpha);
    } else if (alpha < 0.5 && lower->has_pose) {
        sample->has_pose = true;
        sample->transform = lower->transform;
    } else if (upper->has_pose) {
        sample->has_pose = true;
        sample->transform = upper->transform;
    }

    sample->has_body_twist = interpolateOptionalVector(lower->has_body_twist, lower->body_twist, upper->has_body_twist,
                                                       upper->body_twist, alpha, &sample->body_twist);
    sample->has_body_acceleration =
        interpolateOptionalVector(lower->has_body_acceleration, lower->body_acceleration, upper->has_body_acceleration,
                                  upper->body_acceleration, alpha, &sample->body_acceleration);
    sample->has_twist =
        interpolateOptionalVector(lower->has_twist, lower->twist, upper->has_twist, upper->twist, alpha,
                                  &sample->twist);
    sample->has_acceleration =
        interpolateOptionalVector(lower->has_acceleration, lower->acceleration, upper->has_acceleration,
                                  upper->acceleration, alpha, &sample->acceleration);
    sample->has_external_wrench =
        interpolateOptionalVector(lower->has_external_wrench, lower->external_wrench, upper->has_external_wrench,
                                  upper->external_wrench, alpha, &sample->external_wrench);
    sample->has_q_nominal = interpolateOptionalVector(lower->has_q_nominal, lower->q_nominal, upper->has_q_nominal,
                                                      upper->q_nominal, alpha, &sample->q_nominal);
    return true;
}

ControllerRuntime::DesiredState ControllerRuntime::selectDesiredState(const ros::Time &time,
                                                                      const math::ModelData &model_data) {
    DesiredState desired;
    desired.transform = startup_transform_;
    desired.q_nominal = nominalJointPosition();
    desired.detail = "hold_joint_position";

    const TrajectoryCommand *trajectory = trajectory_buffer_.readFromRT();
    TrajectoryPoint sample;
    if (trajectory == nullptr || !sampleTrajectory(*trajectory, time, &sample)) {
        return desired;
    }
    if (!sample.has_pose) {
        desired.detail = "hold_joint_position_trajectory_missing_pose";
        return desired;
    }

    desired.active_reference = true;
    desired.transform = sample.transform;
    if (sample.has_body_twist) {
        desired.body_twist = sample.body_twist;
    } else if (sample.has_twist) {
        desired.body_twist = lie::adjoint(sample.transform.inverse()) * sample.twist;
    } else {
        desired.body_twist = math::Vector6d::Zero();
    }
    if (sample.has_body_acceleration) {
        desired.body_acceleration = sample.body_acceleration;
    } else if (sample.has_acceleration) {
        desired.body_acceleration = lie::adjoint(sample.transform.inverse()) * sample.acceleration;
    } else {
        desired.body_acceleration = math::Vector6d::Zero();
    }
    desired.external_wrench = sample.has_external_wrench ? sample.external_wrench : math::Vector6d::Zero();
    desired.q_nominal = sample.has_q_nominal ? sample.q_nominal : nominalJointPosition();
    desired.detail = "tracking_trajectory";

    const math::Vector6d error = lie::logTransform(model_data.transform.inverse() * desired.transform);
    if ((max_position_error_ > 0.0 && error.head<3>().norm() > max_position_error_) ||
        (max_orientation_error_ > 0.0 && error.tail<3>().norm() > max_orientation_error_)) {
        desired.active_reference = false;
        desired.transform = startup_transform_;
        desired.body_twist = math::Vector6d::Zero();
        desired.body_acceleration = math::Vector6d::Zero();
        desired.external_wrench = math::Vector6d::Zero();
        desired.q_nominal = nominalJointPosition();
        desired.detail = "hold_joint_position_trajectory_error_limit";
        return desired;
    }

    return desired;
}

ControllerRuntime::ExternalWrenchFeedback ControllerRuntime::selectExternalWrenchFeedback(const ros::Time &time) {
    ExternalWrenchFeedback feedback;
    if (!external_wrench_feedback_enabled_) {
        return feedback;
    }

    const ExternalWrenchSample *sample = external_wrench_buffer_.readFromRT();
    if (sample == nullptr || !sample->valid) {
        return feedback;
    }

    if (external_wrench_timeout_ > 0.0 && !sample->stamp.isZero() &&
        (time - sample->stamp).toSec() > external_wrench_timeout_) {
        return feedback;
    }

    feedback.active = true;
    feedback.wrench = sample->wrench;
    return feedback;
}

void ControllerRuntime::prepareNoReferenceHold(const math::ModelData &model_data) {
    if (!no_reference_hold_initialized_) {
        no_reference_hold_joint_position_ = startup_joint_position_;
        no_reference_hold_initialized_ = true;
    } else if (had_active_reference_last_cycle_) {
        no_reference_hold_joint_position_ = model_data.q;
    }
}

math::Vector7d ControllerRuntime::computeNoReferenceHoldTorque(const math::ModelData &model_data) const {
    const math::Vector7d posture_error = no_reference_hold_joint_position_ - model_data.q;
    const math::Vector7d velocity_error = -model_data.dq;
    return model_data.coriolis + no_reference_joint_stiffness_ * posture_error +
           no_reference_joint_damping_ * velocity_error;
}

void ControllerRuntime::finishCycle(bool active_reference) { had_active_reference_last_cycle_ = active_reference; }

void ControllerRuntime::publishStatus(const ros::Time &time, const DesiredState &desired, const math::Vector6d &error,
                                      const math::Vector6d &error_dot, const math::Vector7d &commanded_torque,
                                      bool torque_rate_saturated, const math::ModelData &model_data,
                                      const math::Vector6d &effective_external_wrench,
                                      bool external_wrench_feedback_active) {
    if (!status_publisher_) {
        return;
    }
    const double interval = 1.0 / status_publish_rate_;
    if (!last_status_publish_time_.isZero() && (time - last_status_publish_time_).toSec() < interval) {
        return;
    }
    if (!status_publisher_->trylock()) {
        return;
    }

    auto &message = status_publisher_->msg_;
    message.header.stamp = time;
    message.active_reference = desired.active_reference;
    message.detail = desired.detail;
    for (std::size_t index = 0; index < math::kTaskDof; ++index) {
        message.error[index] = error[static_cast<Eigen::Index>(index)];
        message.error_dot[index] = error_dot[static_cast<Eigen::Index>(index)];
        message.external_wrench[index] = effective_external_wrench[static_cast<Eigen::Index>(index)];
    }
    for (std::size_t index = 0; index < math::kJointDof; ++index) {
        message.commanded_torque[index] = commanded_torque[static_cast<Eigen::Index>(index)];
        message.measured_external_torque[index] = model_data.tau_ext[static_cast<Eigen::Index>(index)];
    }
    message.external_wrench_feedback_active = external_wrench_feedback_active;
    message.torque_rate_saturated = torque_rate_saturated;
    status_publisher_->unlockAndPublish();
    last_status_publish_time_ = time;
}

const std::string &ControllerRuntime::trajectoryTopic() const { return trajectory_topic_; }

const std::string &ControllerRuntime::statusTopic() const { return status_topic_; }

bool ControllerRuntime::externalWrenchFeedbackEnabled() const { return external_wrench_feedback_enabled_; }

const std::string &ControllerRuntime::externalWrenchTopic() const { return external_wrench_topic_; }

const math::Vector7d &ControllerRuntime::nominalJointPosition() const { return home_joint_position_; }

} // namespace space_assembly_control
