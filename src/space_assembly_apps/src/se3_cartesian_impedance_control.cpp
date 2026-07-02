#include <algorithm>
#include <string>

#include <Eigen/Core>
#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_msgs/Se3Reference.h>

namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

/**
 * @brief SE(3) 笛卡尔阻抗控制 hold 示例入口。
 *
 * 节点读取第一帧 Franka O_T_EE，经 T_EE_attachment 转换后，
 * 持续发布固定 attachment TCP 位姿作为 Se3Reference。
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
    std::string reference_topic;
    std::string base_frame_id;
    std::string detail;
    double publish_rate = 100.0;
    double wait_timeout = 30.0;

    ros::NodeHandle topics_nh(private_nh, "topics");
    ros::NodeHandle frames_nh(private_nh, "frames");
    ros::NodeHandle tcp_nh(private_nh, "tcp");
    ros::NodeHandle publisher_nh(private_nh, "publisher");

    topics_nh.param<std::string>("state", state_topic, "/franka_state_controller/franka_states");
    topics_nh.param<std::string>("reference", reference_topic, "/space_assembly/control/reference");
    frames_nh.param<std::string>("base_frame_id", base_frame_id, "panda_link0");
    publisher_nh.param<std::string>("detail", detail, "se3_cartesian_impedance_control_hold_current_pose");
    publisher_nh.param("publish_rate", publish_rate, publish_rate);
    publisher_nh.param("wait_timeout", wait_timeout, wait_timeout);

    tcp_frame::TcpFrameConfig tcp_config;
    if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_config)) {
        ROS_FATAL("se3_cartesian_impedance_control: failed to read TCP frame parameters");
        return 1;
    }

    publish_rate = std::max(1.0, publish_rate);
    wait_timeout = std::max(0.1, wait_timeout);

    // 示例节点只读取第一帧当前 TCP 位姿，之后固定该位姿作为 hold reference。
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

    space_assembly_msgs::Se3Reference reference;
    reference.header.frame_id = base_frame_id;
    reference.frame_id = tcp_config.frame_id;
    reference.pose = transformations::poseFromTransform(transform_base_tcp);
    reference.has_body_twist = false;
    reference.has_body_acceleration = false;
    reference.has_external_wrench = false;
    reference.has_q_nominal = false;
    reference.detail = detail;

    // reference 使用 latched publisher，晚启动的控制器也能收到最近一次目标。
    ros::Publisher publisher = nh.advertise<space_assembly_msgs::Se3Reference>(reference_topic, 1, true);
    ros::Rate rate(publish_rate);

    ROS_INFO_STREAM("se3_cartesian_impedance_control: publishing hold reference to "
                    << reference_topic << " at " << publish_rate << " Hz");
    while (ros::ok()) {
        // 只刷新时间戳，不改变目标位姿；实时闭环仍由控制器内部执行。
        reference.header.stamp = ros::Time::now();
        publisher.publish(reference);
        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
