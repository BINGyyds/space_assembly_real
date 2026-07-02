#include <algorithm>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/Accel.h>
#include <geometry_msgs/Twist.h>
#include <ros/ros.h>
#include <space_assembly_common/se3_lie.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/Se3Reference.h>

#include "space_assembly_planner/se3_quintic_trajectory.h"

namespace {

namespace lie = space_assembly_common::se3_lie;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

/**
 * @brief 从 ROS 参数读取 6 维 SE(3) 增量。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param output 输出 6 维向量，顺序为 [x, y, z, rx, ry, rz]。
 * @return 参数读取成功且长度正确时返回 true。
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

}  // 匿名命名空间

/**
 * @brief SE(3) 五次轨迹 reference 发布节点入口。
 *
 * 节点读取第一帧 Franka O_T_EE，经 T_EE_attachment 转换为 attachment 起点，
 * 根据 relative_delta_body 生成单段 SE(3) 轨迹，并持续发布 Se3Reference。
 *
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 节点正常退出返回 0，参数错误或等待 Franka state 超时返回非零。
 */
int main(int argc, char** argv)
{
    ros::init(argc, argv, "se3_trajectory_reference_publisher");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    std::string state_topic;
    std::string reference_topic;
    std::string base_frame_id;
    std::string detail;
    double duration = 5.0;
    double publish_rate = 100.0;
    double wait_timeout = 30.0;
    double max_translation_delta = 0.05;
    double max_rotation_delta = 0.35;

    ros::NodeHandle topics_nh(private_nh, "topics");
    ros::NodeHandle frames_nh(private_nh, "frames");
    ros::NodeHandle tcp_nh(private_nh, "tcp");
    ros::NodeHandle publisher_nh(private_nh, "publisher");
    ros::NodeHandle trajectory_nh(private_nh, "trajectory");

    topics_nh.param<std::string>("state", state_topic, "/franka_state_controller/franka_states");
    topics_nh.param<std::string>("reference", reference_topic, "/space_assembly/control/reference");
    frames_nh.param<std::string>("base_frame_id", base_frame_id, "panda_link0");
    publisher_nh.param<std::string>("detail", detail, "se3_trajectory_tracking");
    trajectory_nh.param("duration", duration, duration);
    publisher_nh.param("publish_rate", publish_rate, publish_rate);
    publisher_nh.param("wait_timeout", wait_timeout, wait_timeout);
    trajectory_nh.param("max_translation_delta", max_translation_delta, max_translation_delta);
    trajectory_nh.param("max_rotation_delta", max_rotation_delta, max_rotation_delta);

    if (duration <= 0.0) {
        ROS_FATAL("se3_trajectory_reference_publisher: duration must be positive");
        return 1;
    }

    tcp_frame::TcpFrameConfig tcp_config;
    if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_config)) {
        ROS_FATAL("se3_trajectory_reference_publisher: failed to read TCP frame parameters");
        return 1;
    }

    lie::Vector6d relative_delta_body = lie::Vector6d::Zero();
    if (!readVector6Param(trajectory_nh, "relative_delta_body", &relative_delta_body)) {
        ROS_FATAL("se3_trajectory_reference_publisher: failed to read relative_delta_body");
        return 1;
    }

    if (max_translation_delta > 0.0 && relative_delta_body.head<3>().norm() > max_translation_delta) {
        ROS_FATAL_STREAM("se3_trajectory_reference_publisher: translation delta exceeds max_translation_delta");
        return 1;
    }
    if (max_rotation_delta > 0.0 && relative_delta_body.tail<3>().norm() > max_rotation_delta) {
        ROS_FATAL_STREAM("se3_trajectory_reference_publisher: rotation delta exceeds max_rotation_delta");
        return 1;
    }

    publish_rate = std::max(1.0, publish_rate);
    wait_timeout = std::max(0.1, wait_timeout);

    ROS_INFO_STREAM("se3_trajectory_reference_publisher: waiting for current Franka state on " << state_topic);
    const auto state =
        ros::topic::waitForMessage<franka_msgs::FrankaState>(state_topic, nh, ros::Duration(wait_timeout));
    if (!state) {
        ROS_FATAL_STREAM("se3_trajectory_reference_publisher: timed out waiting for " << state_topic);
        return 1;
    }

    const Eigen::Matrix4d transform_base_ee = transformations::transformFromFrankaArray(state->O_T_EE);
    const Eigen::Matrix4d transform_base_tcp =
        tcp_frame::transformBaseTcp(transform_base_ee, tcp_config.transform_ee_tcp);

    space_assembly_planner::Se3QuinticTrajectory trajectory(
        transform_base_tcp, relative_delta_body, duration);

    space_assembly_msgs::Se3Reference reference;
    reference.header.frame_id = base_frame_id;
    reference.frame_id = tcp_config.frame_id;
    reference.has_body_twist = true;
    reference.has_body_acceleration = true;
    reference.has_external_wrench = false;
    reference.has_q_nominal = false;
    reference.detail = detail;

    ros::Publisher publisher = nh.advertise<space_assembly_msgs::Se3Reference>(reference_topic, 1, true);
    ros::Rate rate(publish_rate);
    const ros::Time start_time = ros::Time::now();

    ROS_INFO_STREAM("se3_trajectory_reference_publisher: publishing trajectory reference to "
                    << reference_topic << " for " << duration << " s at " << publish_rate << " Hz");
    while (ros::ok()) {
        const ros::Time now = ros::Time::now();
        const double elapsed = (now - start_time).toSec();
        const auto sample = trajectory.sample(elapsed);

        reference.header.stamp = now;
        reference.pose = transformations::poseFromTransform(sample.transform);
        fillTwist(sample.body_twist, &reference.body_twist);
        fillAccel(sample.body_acceleration, &reference.body_acceleration);
        publisher.publish(reference);

        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
