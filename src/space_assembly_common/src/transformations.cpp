#include "space_assembly_common/transformations.h"

namespace space_assembly_common {
namespace transformations {

Eigen::Matrix4d transformFromFrankaArray(const franka_msgs::FrankaState::_O_T_EE_type& values)
{
    return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(values.data());
}

geometry_msgs::Pose poseFromTransform(const Eigen::Matrix4d& transform)
{
    geometry_msgs::Pose pose;
    const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
    Eigen::Quaterniond quaternion(rotation);
    if (quaternion.norm() < 1.0e-9) {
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

Eigen::Matrix4d transformFromPose(const geometry_msgs::Pose& pose)
{
    Eigen::Quaterniond quaternion(pose.orientation.w,
                                  pose.orientation.x,
                                  pose.orientation.y,
                                  pose.orientation.z);
    if (quaternion.norm() < 1.0e-9) {
        quaternion = Eigen::Quaterniond::Identity();
    } else {
        quaternion.normalize();
    }

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) = quaternion.toRotationMatrix();
    transform(0, 3) = pose.position.x;
    transform(1, 3) = pose.position.y;
    transform(2, 3) = pose.position.z;
    return transform;
}

se3_lie::Vector6d vectorFromTwist(const geometry_msgs::Twist& twist)
{
    se3_lie::Vector6d output = se3_lie::Vector6d::Zero();
    output << twist.linear.x, twist.linear.y, twist.linear.z,
        twist.angular.x, twist.angular.y, twist.angular.z;
    return output;
}

se3_lie::Vector6d vectorFromAccel(const geometry_msgs::Accel& acceleration)
{
    se3_lie::Vector6d output = se3_lie::Vector6d::Zero();
    output << acceleration.linear.x, acceleration.linear.y, acceleration.linear.z,
        acceleration.angular.x, acceleration.angular.y, acceleration.angular.z;
    return output;
}

se3_lie::Vector6d vectorFromWrench(const geometry_msgs::Wrench& wrench)
{
    se3_lie::Vector6d output = se3_lie::Vector6d::Zero();
    output << wrench.force.x, wrench.force.y, wrench.force.z,
        wrench.torque.x, wrench.torque.y, wrench.torque.z;
    return output;
}

Eigen::Vector3d forceFromWrenchStamped(const geometry_msgs::WrenchStamped& message)
{
    return Eigen::Vector3d(message.wrench.force.x, message.wrench.force.y, message.wrench.force.z);
}

Eigen::Vector3d torqueFromWrenchStamped(const geometry_msgs::WrenchStamped& message)
{
    return Eigen::Vector3d(message.wrench.torque.x, message.wrench.torque.y, message.wrench.torque.z);
}

}  // 命名空间 transformations
}  // 命名空间 space_assembly_common
