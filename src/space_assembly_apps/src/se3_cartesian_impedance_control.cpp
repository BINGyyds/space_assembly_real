#include <algorithm>
#include <string>

#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <ros/ros.h>
#include <space_assembly_msgs/Se3Reference.h>

namespace {

Eigen::Matrix4d transformFromFrankaArray(const franka_msgs::FrankaState::_O_T_EE_type& values)
{
    return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(values.data());
}

geometry_msgs::Pose poseFromTransform(const Eigen::Matrix4d& transform)
{
    geometry_msgs::Pose pose;
    const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
    Eigen::Quaterniond quaternion(rotation);
    if (quaternion.norm() < 1e-9) {
        quaternion = Eigen::Quaterniond::Identity();
    } else {
        quaternion.normalize();
    }
    if (quaternion.w() < 0.0) {
        quaternion.coeffs() *= -1.0;
    }

    pose.position.x = transform(0, 3);
    pose.position.y = transform(1, 3);
    pose.position.z = transform(2, 3);
    pose.orientation.x = quaternion.x();
    pose.orientation.y = quaternion.y();
    pose.orientation.z = quaternion.z();
    pose.orientation.w = quaternion.w();
    return pose;
}

}  // 匿名命名空间

int main(int argc, char** argv)
{
    ros::init(argc, argv, "se3_cartesian_impedance_control");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    std::string state_topic;
    std::string reference_topic;
    std::string frame_id;
    std::string detail;
    double publish_rate = 100.0;
    double wait_timeout = 30.0;

    private_nh.param<std::string>("state_topic", state_topic, "/franka_state_controller/franka_states");
    private_nh.param<std::string>("reference_topic", reference_topic, "/space_assembly/se3/reference");
    private_nh.param<std::string>("frame_id", frame_id, "panda_link0");
    private_nh.param<std::string>("detail", detail, "se3_cartesian_impedance_control_hold_current_pose");
    private_nh.param("publish_rate", publish_rate, publish_rate);
    private_nh.param("wait_timeout", wait_timeout, wait_timeout);

    publish_rate = std::max(1.0, publish_rate);
    wait_timeout = std::max(0.1, wait_timeout);

    ROS_INFO_STREAM("se3_cartesian_impedance_control: waiting for current Franka state on " << state_topic);
    const auto state =
        ros::topic::waitForMessage<franka_msgs::FrankaState>(state_topic, nh, ros::Duration(wait_timeout));
    if (!state) {
        ROS_FATAL_STREAM("se3_cartesian_impedance_control: timed out waiting for " << state_topic);
        return 1;
    }

    space_assembly_msgs::Se3Reference reference;
    reference.header.frame_id = frame_id;
    reference.frame_id = frame_id;
    reference.pose = poseFromTransform(transformFromFrankaArray(state->O_T_EE));
    reference.has_body_twist = false;
    reference.has_body_acceleration = false;
    reference.has_external_wrench = false;
    reference.has_q_nominal = false;
    reference.detail = detail;

    ros::Publisher publisher = nh.advertise<space_assembly_msgs::Se3Reference>(reference_topic, 1, true);
    ros::Rate rate(publish_rate);

    ROS_INFO_STREAM("se3_cartesian_impedance_control: publishing hold reference to "
                    << reference_topic << " at " << publish_rate << " Hz");
    while (ros::ok()) {
        reference.header.stamp = ros::Time::now();
        publisher.publish(reference);
        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
