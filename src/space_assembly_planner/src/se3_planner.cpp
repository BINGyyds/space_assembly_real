#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Core>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/Accel.h>
#include <geometry_msgs/Twist.h>
#include <ros/ros.h>
#include <space_assembly_common/se3_lie.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/PlannerCommand.h>
#include <space_assembly_msgs/PlannerStatus.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <space_assembly_msgs/ReferenceTrajectoryPoint.h>

#include "space_assembly_planner/se3_quintic_trajectory.h"

namespace {

namespace lie = space_assembly_common::se3_lie;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

/**
 * @brief 从 ROS 参数读取 6 维向量。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param output 输出向量，顺序为 [x, y, z, rx, ry, rz]。
 * @return 读取成功且长度正确时返回 true。
 */
bool readVector6Param(const ros::NodeHandle& node_handle, const std::string& name, lie::Vector6d* output)
{
    std::vector<double> values;
    if (!transformations::readVectorParam(node_handle, name, std::vector<double>(6, 0.0), &values)) {
        return false;
    }
    for (std::size_t index = 0; index < values.size(); ++index) {
        (*output)[static_cast<Eigen::Index>(index)] = values[index];
    }
    return true;
}

/**
 * @brief 将 6 维 body twist 写入 ROS Twist。
 * @param value 6 维向量，顺序为 [linear, angular]。
 * @param message 输出 ROS Twist。
 */
void fillTwist(const lie::Vector6d& value, geometry_msgs::Twist* message)
{
    message->linear.x = value[0];
    message->linear.y = value[1];
    message->linear.z = value[2];
    message->angular.x = value[3];
    message->angular.y = value[4];
    message->angular.z = value[5];
}

/**
 * @brief 将 6 维 body acceleration 写入 ROS Accel。
 * @param value 6 维向量，顺序为 [linear, angular]。
 * @param message 输出 ROS Accel。
 */
void fillAccel(const lie::Vector6d& value, geometry_msgs::Accel* message)
{
    message->linear.x = value[0];
    message->linear.y = value[1];
    message->linear.z = value[2];
    message->angular.x = value[3];
    message->angular.y = value[4];
    message->angular.z = value[5];
}

/**
 * @brief 根据字符串解析 PlannerCommand 目标类型。
 * @param name 类型名称。
 * @return PlannerCommand 中定义的 target_type 常量。
 */
std::uint8_t parseTargetType(const std::string& name)
{
    if (name == "absolute") {
        return space_assembly_msgs::PlannerCommand::TARGET_TYPE_ABSOLUTE;
    }
    if (name == "hold_current_tcp") {
        return space_assembly_msgs::PlannerCommand::TARGET_TYPE_HOLD_CURRENT_TCP;
    }
    return space_assembly_msgs::PlannerCommand::TARGET_TYPE_RELATIVE_TO_CURRENT_TCP;
}

}  // 匿名命名空间

/**
 * @brief 常驻 SE(3) planner 节点。
 *
 * 节点只负责非实时规划：接收 PlannerCommand，读取当前 attachment TCP 位姿，
 * 生成两段式五次 SE(3) ReferenceTrajectory，并发布给 1 kHz 控制器。
 */
class Se3PlannerNode
{
public:
    /**
     * @brief 构造 planner 节点并建立 ROS 通信。
     * @param nh 全局 NodeHandle。
     * @param private_nh 私有 NodeHandle。
     */
    Se3PlannerNode(ros::NodeHandle nh, ros::NodeHandle private_nh)
        : nh_(std::move(nh)),
          private_nh_(std::move(private_nh))
    {
        loadParameters();

        command_subscriber_ = nh_.subscribe(command_topic_, 10, &Se3PlannerNode::commandCallback, this);
        state_subscriber_ = nh_.subscribe(state_topic_, 1, &Se3PlannerNode::stateCallback, this);
        trajectory_publisher_ =
            nh_.advertise<space_assembly_msgs::ReferenceTrajectory>(trajectory_topic_, 1, true);
        status_publisher_ = nh_.advertise<space_assembly_msgs::PlannerStatus>(status_topic_, 10);

        if (status_publish_rate_ > 0.0) {
            status_timer_ = nh_.createTimer(ros::Duration(1.0 / status_publish_rate_),
                                            &Se3PlannerNode::statusTimerCallback,
                                            this);
        }
        if (auto_start_) {
            auto_start_deadline_ = ros::Time::now() + ros::Duration(auto_start_wait_timeout_);
            auto_start_timer_ = nh_.createTimer(ros::Duration(0.1),
                                                &Se3PlannerNode::autoStartTimerCallback,
                                                this);
        }

        publishStatus("idle", 0.0, "se3_planner_ready");
        ROS_INFO_STREAM("se3_planner: command topic = " << command_topic_);
        ROS_INFO_STREAM("se3_planner: trajectory topic = " << trajectory_topic_);
    }

private:
    /**
     * @brief 从参数服务器读取 planner 配置。
     */
    void loadParameters()
    {
        ros::NodeHandle topics_nh(private_nh_, "topics");
        ros::NodeHandle frames_nh(private_nh_, "frames");
        ros::NodeHandle tcp_nh(private_nh_, "tcp");
        ros::NodeHandle planner_nh(private_nh_, "planner");
        ros::NodeHandle default_command_nh(private_nh_, "default_command");

        topics_nh.param<std::string>("state", state_topic_, "/franka_state_controller/franka_states");
        topics_nh.param<std::string>("command", command_topic_, "/space_assembly/planner/command");
        topics_nh.param<std::string>("trajectory", trajectory_topic_, "/space_assembly/control/trajectory");
        topics_nh.param<std::string>("status", status_topic_, "/space_assembly/planner/status");
        frames_nh.param<std::string>("base_frame_id", base_frame_id_, "panda_link0");

        if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_config_)) {
            throw std::runtime_error("se3_planner failed to read TCP frame parameters");
        }

        planner_nh.param("trajectory_dt", trajectory_dt_, trajectory_dt_);
        planner_nh.param("approach_distance", approach_distance_, approach_distance_);
        planner_nh.param("first_duration", first_duration_, first_duration_);
        planner_nh.param("second_duration", second_duration_, second_duration_);
        planner_nh.param("hold_duration", hold_duration_, hold_duration_);
        planner_nh.param("hold_last_point", hold_last_point_, hold_last_point_);
        planner_nh.param("max_translation_delta", max_translation_delta_, max_translation_delta_);
        planner_nh.param("max_rotation_delta", max_rotation_delta_, max_rotation_delta_);
        planner_nh.param("status_publish_rate", status_publish_rate_, status_publish_rate_);

        default_command_nh.param("auto_start", auto_start_, auto_start_);
        default_command_nh.param("wait_timeout", auto_start_wait_timeout_, auto_start_wait_timeout_);
        default_command_nh.param<std::string>("command_id", default_command_id_, "se3_two_stage_default");
        default_command_nh.param<std::string>("target_type", default_target_type_, "relative_to_current_tcp");
        default_command_nh.param<std::string>("detail", default_command_detail_, "se3_two_stage_default_command");
        if (!readVector6Param(default_command_nh, "relative_delta_body", &default_relative_delta_body_)) {
            throw std::runtime_error("se3_planner failed to read default_command/relative_delta_body");
        }

        trajectory_dt_ = std::max(1.0e-4, trajectory_dt_);
        first_duration_ = std::max(1.0e-3, first_duration_);
        second_duration_ = std::max(1.0e-3, second_duration_);
        hold_duration_ = std::max(1.0e-3, hold_duration_);
        approach_distance_ = std::max(0.0, approach_distance_);
        status_publish_rate_ = std::max(0.0, status_publish_rate_);
        auto_start_wait_timeout_ = std::max(0.1, auto_start_wait_timeout_);
    }

    /**
     * @brief 缓存最新 Franka state。
     * @param message Franka state 消息。
     */
    void stateCallback(const franka_msgs::FrankaStateConstPtr& message)
    {
        latest_state_ = *message;
        has_state_ = true;
    }

    /**
     * @brief 接收外部规划命令。
     * @param message PlannerCommand 消息。
     */
    void commandCallback(const space_assembly_msgs::PlannerCommandConstPtr& message)
    {
        handleCommand(*message);
    }

    /**
     * @brief 自动启动默认规划命令。
     * @param event ROS 定时器事件。
     */
    void autoStartTimerCallback(const ros::TimerEvent&)
    {
        if (auto_command_sent_) {
            return;
        }
        if (!has_state_) {
            if (ros::Time::now() > auto_start_deadline_) {
                publishStatus("error", 0.0, "auto_start_timeout_waiting_for_franka_state");
                auto_command_sent_ = true;
            }
            return;
        }

        space_assembly_msgs::PlannerCommand command;
        command.header.stamp = ros::Time::now();
        command.header.frame_id = base_frame_id_;
        command.command_id = default_command_id_;
        command.target_type = parseTargetType(default_target_type_);
        for (std::size_t index = 0; index < lie::kTaskDof; ++index) {
            command.relative_delta_body[index] = default_relative_delta_body_[static_cast<Eigen::Index>(index)];
        }
        command.detail = default_command_detail_;
        auto_command_sent_ = true;
        handleCommand(command);
    }

    /**
     * @brief 发布 planner 心跳状态。
     * @param event ROS 定时器事件。
     */
    void statusTimerCallback(const ros::TimerEvent&)
    {
        publishStatus(current_status_state_, current_status_progress_, current_status_detail_);
    }

    /**
     * @brief 执行一次规划命令。
     * @param command 外部或自动生成的规划命令。
     */
    void handleCommand(const space_assembly_msgs::PlannerCommand& command)
    {
        active_command_id_ = command.command_id.empty() ? "se3_planner_command" : command.command_id;
        publishStatus("planning", 0.1, "command_received");

        if (!has_state_) {
            publishStatus("error", 0.0, "missing_franka_state");
            return;
        }

        const Eigen::Matrix4d start_transform = currentTcpTransform();
        Eigen::Matrix4d final_transform = start_transform;

        try {
            final_transform = resolveFinalTransform(command, start_transform);
            const space_assembly_msgs::ReferenceTrajectory trajectory =
                buildTrajectory(command, start_transform, final_transform);
            trajectory_publisher_.publish(trajectory);
            publishStatus("ready", 1.0, "trajectory_published");
            ROS_INFO_STREAM("se3_planner: published trajectory `" << trajectory.trajectory_id
                                                                  << "` with " << trajectory.points.size()
                                                                  << " points");
        } catch (const std::exception& error) {
            publishStatus("error", 0.0, error.what());
            ROS_ERROR_STREAM("se3_planner: " << error.what());
        }
    }

    /**
     * @brief 根据当前 Franka O_T_EE 计算 attachment TCP 位姿。
     * @return 当前 base 到 attachment 的齐次变换。
     */
    Eigen::Matrix4d currentTcpTransform() const
    {
        const Eigen::Matrix4d transform_base_ee = transformations::transformFromFrankaArray(latest_state_.O_T_EE);
        return tcp_frame::transformBaseTcp(transform_base_ee, tcp_config_.transform_ee_tcp);
    }

    /**
     * @brief 解析命令目标位姿。
     * @param command 规划命令。
     * @param start_transform 当前 TCP 起点位姿。
     * @return 目标 TCP 位姿。
     */
    Eigen::Matrix4d resolveFinalTransform(const space_assembly_msgs::PlannerCommand& command,
                                          const Eigen::Matrix4d& start_transform) const
    {
        if (command.target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_HOLD_CURRENT_TCP) {
            return start_transform;
        }

        if (command.target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_ABSOLUTE) {
            if (!command.header.frame_id.empty() && command.header.frame_id != base_frame_id_) {
                throw std::runtime_error("absolute target frame must match base_frame_id");
            }
            const Eigen::Matrix4d target = transformations::transformFromPose(command.target_pose);
            checkDelta(lie::logSe3(start_transform.inverse() * target));
            return target;
        }

        lie::Vector6d delta = lie::Vector6d::Zero();
        for (std::size_t index = 0; index < lie::kTaskDof; ++index) {
            delta[static_cast<Eigen::Index>(index)] = command.relative_delta_body[index];
        }
        checkDelta(delta);
        return start_transform * lie::expSe3(delta);
    }

    /**
     * @brief 检查目标增量是否超过配置的安全上限。
     * @param delta_body SE(3) body-frame 增量。
     */
    void checkDelta(const lie::Vector6d& delta_body) const
    {
        if (max_translation_delta_ > 0.0 && delta_body.head<3>().norm() > max_translation_delta_) {
            throw std::runtime_error("translation delta exceeds max_translation_delta");
        }
        if (max_rotation_delta_ > 0.0 && delta_body.tail<3>().norm() > max_rotation_delta_) {
            throw std::runtime_error("rotation delta exceeds max_rotation_delta");
        }
    }

    /**
     * @brief 生成两段式 trajectory。
     * @param command 原始命令。
     * @param start_transform 当前 TCP 起点位姿。
     * @param final_transform 最终 TCP 目标位姿。
     * @return 可直接发送给控制器的 ReferenceTrajectory。
     */
    space_assembly_msgs::ReferenceTrajectory buildTrajectory(const space_assembly_msgs::PlannerCommand& command,
                                                             const Eigen::Matrix4d& start_transform,
                                                             const Eigen::Matrix4d& final_transform) const
    {
        space_assembly_msgs::ReferenceTrajectory trajectory;
        trajectory.header.stamp = ros::Time::now();
        trajectory.header.frame_id = base_frame_id_;
        trajectory.source = "se3_planner";
        trajectory.control_mode = "impedance";
        trajectory.trajectory_id = active_command_id_;
        trajectory.hold_last_point = hold_last_point_;
        trajectory.detail = command.detail.empty() ? "se3_two_stage_planning" : command.detail;

        if (command.target_type == space_assembly_msgs::PlannerCommand::TARGET_TYPE_HOLD_CURRENT_TCP) {
            appendHoldTrajectory(start_transform, trajectory.detail, &trajectory);
            return trajectory;
        }

        const lie::Vector6d direct_delta = lie::logSe3(start_transform.inverse() * final_transform);
        if (direct_delta.norm() < 1.0e-9) {
            appendHoldTrajectory(start_transform, trajectory.detail, &trajectory);
            return trajectory;
        }

        Eigen::Matrix4d approach_transform = final_transform;
        approach_transform.block<3, 1>(0, 3) +=
            final_transform.block<3, 3>(0, 0) * Eigen::Vector3d(0.0, 0.0, approach_distance_);

        const lie::Vector6d first_delta = lie::logSe3(start_transform.inverse() * approach_transform);
        const lie::Vector6d second_delta = lie::logSe3(approach_transform.inverse() * final_transform);
        checkDelta(first_delta);
        checkDelta(second_delta);

        const space_assembly_planner::Se3QuinticTrajectory first_segment(
            start_transform, first_delta, first_duration_);
        const space_assembly_planner::Se3QuinticTrajectory second_segment(
            approach_transform, second_delta, second_duration_);

        appendSegment(first_segment, 0.0, trajectory.detail, false, &trajectory);
        appendSegment(second_segment, first_duration_, trajectory.detail, true, &trajectory);
        return trajectory;
    }

    /**
     * @brief 追加一段 SE(3) 五次轨迹采样点。
     * @param segment 轨迹段。
     * @param segment_start_time 该段在整段 trajectory 中的起始时间。
     * @param detail 写入每个点的说明文本。
     * @param skip_first_point 是否跳过该段 t=0 点，避免段边界重复。
     * @param trajectory 输出 ReferenceTrajectory。
     */
    void appendSegment(const space_assembly_planner::Se3QuinticTrajectory& segment,
                       double segment_start_time,
                       const std::string& detail,
                       bool skip_first_point,
                       space_assembly_msgs::ReferenceTrajectory* trajectory) const
    {
        const std::size_t step_count =
            static_cast<std::size_t>(std::ceil(segment.duration() / trajectory_dt_));
        for (std::size_t index = 0; index <= step_count; ++index) {
            if (skip_first_point && index == 0) {
                continue;
            }
            const double local_time =
                (index == step_count) ? segment.duration() :
                                        std::min(segment.duration(), static_cast<double>(index) * trajectory_dt_);
            const auto sample = segment.sample(local_time);
            trajectory->points.push_back(makeTrajectoryPoint(segment_start_time + local_time, sample, detail));
        }
    }

    /**
     * @brief 追加保持当前 TCP 的短 trajectory。
     * @param transform 当前 TCP 位姿。
     * @param detail 写入每个点的说明文本。
     * @param trajectory 输出 ReferenceTrajectory。
     */
    void appendHoldTrajectory(const Eigen::Matrix4d& transform,
                              const std::string& detail,
                              space_assembly_msgs::ReferenceTrajectory* trajectory) const
    {
        space_assembly_planner::Se3TrajectorySample sample;
        sample.transform = transform;
        sample.body_twist = lie::Vector6d::Zero();
        sample.body_acceleration = lie::Vector6d::Zero();
        sample.finished = false;
        trajectory->points.push_back(makeTrajectoryPoint(0.0, sample, detail));
        trajectory->points.push_back(makeTrajectoryPoint(hold_duration_, sample, detail));
    }

    /**
     * @brief 将内部轨迹采样结果转换成 ROS trajectory point。
     * @param time_from_start 相对整条 trajectory 起点的时间。
     * @param sample 内部 SE(3) 轨迹采样。
     * @param detail 写入点的说明文本。
     * @return ROS ReferenceTrajectoryPoint。
     */
    space_assembly_msgs::ReferenceTrajectoryPoint makeTrajectoryPoint(
        double time_from_start,
        const space_assembly_planner::Se3TrajectorySample& sample,
        const std::string& detail) const
    {
        space_assembly_msgs::ReferenceTrajectoryPoint point;
        point.time_from_start = ros::Duration(time_from_start);
        point.frame_id = tcp_config_.frame_id;
        point.has_pose = true;
        point.pose = transformations::poseFromTransform(sample.transform);
        point.has_twist = false;
        point.has_acceleration = false;
        point.has_body_twist = true;
        fillTwist(sample.body_twist, &point.body_twist);
        point.has_body_acceleration = true;
        fillAccel(sample.body_acceleration, &point.body_acceleration);
        point.has_wrench = false;
        point.has_joint_position = false;
        point.has_joint_velocity = false;
        point.detail = detail;
        return point;
    }

    /**
     * @brief 发布 planner 状态。
     * @param state 状态名称。
     * @param progress 进度，范围 [0, 1]。
     * @param detail 说明文本。
     */
    void publishStatus(const std::string& state, double progress, const std::string& detail)
    {
        current_status_state_ = state;
        current_status_progress_ = static_cast<float>(std::max(0.0, std::min(1.0, progress)));
        current_status_detail_ = detail;

        space_assembly_msgs::PlannerStatus status;
        status.header.stamp = ros::Time::now();
        status.state = current_status_state_;
        status.progress = current_status_progress_;
        status.active_command_id = active_command_id_;
        status.detail = current_status_detail_;
        status_publisher_.publish(status);
    }

    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    std::string state_topic_;
    std::string command_topic_;
    std::string trajectory_topic_;
    std::string status_topic_;
    std::string base_frame_id_;
    tcp_frame::TcpFrameConfig tcp_config_;
    double trajectory_dt_ = 0.001;
    double approach_distance_ = 0.02;
    double first_duration_ = 5.0;
    double second_duration_ = 5.0;
    double hold_duration_ = 5.0;
    double max_translation_delta_ = 0.05;
    double max_rotation_delta_ = 0.35;
    double status_publish_rate_ = 2.0;
    bool hold_last_point_ = true;
    bool auto_start_ = false;
    bool auto_command_sent_ = false;
    double auto_start_wait_timeout_ = 30.0;
    ros::Time auto_start_deadline_;
    std::string default_command_id_;
    std::string default_target_type_;
    std::string default_command_detail_;
    lie::Vector6d default_relative_delta_body_ = lie::Vector6d::Zero();

    franka_msgs::FrankaState latest_state_;
    bool has_state_ = false;
    std::string active_command_id_;
    std::string current_status_state_ = "idle";
    float current_status_progress_ = 0.0F;
    std::string current_status_detail_ = "se3_planner_ready";

    ros::Subscriber command_subscriber_;
    ros::Subscriber state_subscriber_;
    ros::Publisher trajectory_publisher_;
    ros::Publisher status_publisher_;
    ros::Timer status_timer_;
    ros::Timer auto_start_timer_;
};

/**
 * @brief 常驻 SE(3) planner 节点入口。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 节点正常退出返回 0。
 */
int main(int argc, char** argv)
{
    ros::init(argc, argv, "se3_planner");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    try {
        Se3PlannerNode node(nh, private_nh);
        ros::spin();
    } catch (const std::exception& error) {
        ROS_FATAL_STREAM("se3_planner: " << error.what());
        return 1;
    }

    return 0;
}
