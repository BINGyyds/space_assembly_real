#include <algorithm>
#include <string>

#include <Eigen/Core>
#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>
#include <space_assembly_msgs/ReferenceTrajectoryPoint.h>

namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

/**
 * @brief SE(3) 笛卡尔阻抗控制 hold 示例入口。
 *
 * 节点读取第一帧 Franka O_T_EE，经 T_EE_attachment 转换后，
 * 一次性发布固定 attachment TCP 位姿的整段 ReferenceTrajectory。
 *
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 节点正常退出返回 0，等待 Franka state 超时返回非零。
 */
int main(int argc, char** argv)
{
    ros::init(argc, argv, "se3_cartesian_impedance_control");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    std::string state_topic;
    std::string trajectory_topic;
    std::string base_frame_id;
    std::string detail;
    double hold_duration = 5.0;
    double wait_timeout = 30.0;

    ros::NodeHandle topics_nh(private_nh, "topics");
    ros::NodeHandle frames_nh(private_nh, "frames");
    ros::NodeHandle tcp_nh(private_nh, "tcp");
    ros::NodeHandle publisher_nh(private_nh, "publisher");

    topics_nh.param<std::string>("state", state_topic, "/franka_state_controller/franka_states");
    topics_nh.param<std::string>("trajectory", trajectory_topic, "/space_assembly/control/trajectory");
    frames_nh.param<std::string>("base_frame_id", base_frame_id, "panda_link0");
    publisher_nh.param<std::string>("detail", detail, "se3_cartesian_impedance_control_hold_current_pose");
    publisher_nh.param("hold_duration", hold_duration, hold_duration);
    publisher_nh.param("wait_timeout", wait_timeout, wait_timeout);

    tcp_frame::TcpFrameConfig tcp_config;
    if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_config)) {
        ROS_FATAL("se3_cartesian_impedance_control: failed to read TCP frame parameters");
        return 1;
    }

    hold_duration = std::max(1.0e-3, hold_duration);
    wait_timeout = std::max(0.1, wait_timeout);

    // 示例节点只读取第一帧当前 TCP 位姿，之后固定该位姿作为 hold trajectory。
    ROS_INFO_STREAM("se3_cartesian_impedance_control: waiting for current Franka state on " << state_topic);
    const auto state =
        ros::topic::waitForMessage<franka_msgs::FrankaState>(state_topic, nh, ros::Duration(wait_timeout));
    if (!state) {
        ROS_FATAL_STREAM("se3_cartesian_impedance_control: timed out waiting for " << state_topic);
        return 1;
    }

    const Eigen::Matrix4d transform_base_ee = transformations::transformFromFrankaArray(state->O_T_EE);
    const Eigen::Matrix4d transform_base_tcp =
        tcp_frame::transformBaseTcp(transform_base_ee, tcp_config.transform_ee_tcp);

    const geometry_msgs::Pose hold_pose = transformations::poseFromTransform(transform_base_tcp);
    auto makePoint = [&](double time_from_start) {
        space_assembly_msgs::ReferenceTrajectoryPoint point;
        point.time_from_start = ros::Duration(time_from_start);
        point.frame_id = tcp_config.frame_id;
        point.has_pose = true;
        point.pose = hold_pose;
        point.has_twist = false;
        point.has_acceleration = false;
        point.has_body_twist = false;
        point.has_body_acceleration = false;
        point.has_wrench = false;
        point.has_joint_position = false;
        point.has_joint_velocity = false;
        point.detail = detail;
        return point;
    };

    space_assembly_msgs::ReferenceTrajectory trajectory;
    trajectory.header.stamp = ros::Time::now();
    trajectory.header.frame_id = base_frame_id;
    trajectory.source = "se3_cartesian_impedance_control";
    trajectory.control_mode = "impedance";
    trajectory.trajectory_id = "hold_current_pose";
    trajectory.hold_last_point = true;
    trajectory.detail = detail;
    trajectory.points.push_back(makePoint(0.0));
    trajectory.points.push_back(makePoint(hold_duration));

    // trajectory 使用 latched publisher，晚启动的控制器也能收到最近一次目标。
    ros::Publisher publisher = nh.advertise<space_assembly_msgs::ReferenceTrajectory>(trajectory_topic, 1, true);
    publisher.publish(trajectory);

    ROS_INFO_STREAM("se3_cartesian_impedance_control: published hold trajectory to "
                    << trajectory_topic << " with hold_duration=" << hold_duration
                    << " s; keeping latched publisher alive");
    ros::spin();

    return 0;
}
