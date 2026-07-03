#include "space_assembly_common/transformations.h"

#include <ros/console.h>

namespace space_assembly_common {
namespace transformations {

/**
 * @brief 将 FrankaState::O_T_EE 数组转换为 Eigen 齐次变换矩阵。
 * @param values Franka state 中按列主序存储的 4x4 末端位姿数组。
 * @return Eigen 4x4 齐次变换矩阵，表示 O_T_EE。
 */
Eigen::Matrix4d transformFromFrankaArray(const franka_msgs::FrankaState::_O_T_EE_type& values)
{
    return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(values.data());
}

/**
 * @brief 将 Eigen 齐次变换转换为 ROS Pose。
 * @param transform Eigen 4x4 齐次变换矩阵。
 * @return ROS Pose，位置来自矩阵平移项，姿态四元数已归一化并统一到 w >= 0。
 */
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

/**
 * @brief 将 ROS Pose 转换为 Eigen 齐次变换矩阵。
 * @param pose ROS Pose 消息字段。
 * @return Eigen 4x4 齐次变换矩阵，四元数会先归一化。
 */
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

/**
 * @brief 将 ROS Twist 转换为内部 6 维向量。
 * @param twist ROS Twist 消息字段。
 * @return 顺序为 [linear_x, linear_y, linear_z, angular_x, angular_y, angular_z] 的向量。
 */
lie_group::Vector6d vectorFromTwist(const geometry_msgs::Twist& twist)
{
    lie_group::Vector6d output = lie_group::Vector6d::Zero();
    output << twist.linear.x, twist.linear.y, twist.linear.z,
        twist.angular.x, twist.angular.y, twist.angular.z;
    return output;
}

/**
 * @brief 将 ROS Accel 转换为内部 6 维向量。
 * @param acceleration ROS Accel 消息字段。
 * @return 顺序为 [linear_x, linear_y, linear_z, angular_x, angular_y, angular_z] 的向量。
 */
lie_group::Vector6d vectorFromAccel(const geometry_msgs::Accel& acceleration)
{
    lie_group::Vector6d output = lie_group::Vector6d::Zero();
    output << acceleration.linear.x, acceleration.linear.y, acceleration.linear.z,
        acceleration.angular.x, acceleration.angular.y, acceleration.angular.z;
    return output;
}

/**
 * @brief 将 ROS Wrench 转换为内部 6 维向量。
 * @param wrench ROS Wrench 消息字段。
 * @return 顺序为 [force_x, force_y, force_z, torque_x, torque_y, torque_z] 的向量。
 */
lie_group::Vector6d vectorFromWrench(const geometry_msgs::Wrench& wrench)
{
    lie_group::Vector6d output = lie_group::Vector6d::Zero();
    output << wrench.force.x, wrench.force.y, wrench.force.z,
        wrench.torque.x, wrench.torque.y, wrench.torque.z;
    return output;
}

/**
 * @brief 从 WrenchStamped 中读取三维力。
 * @param message 原始六维力消息。
 * @return message.header.frame_id 对应坐标系下的三维力。
 */
Eigen::Vector3d forceFromWrenchStamped(const geometry_msgs::WrenchStamped& message)
{
    return Eigen::Vector3d(message.wrench.force.x, message.wrench.force.y, message.wrench.force.z);
}

/**
 * @brief 从 WrenchStamped 中读取三维力矩。
 * @param message 原始六维力消息。
 * @return message.header.frame_id 对应坐标系下的三维力矩。
 */
Eigen::Vector3d torqueFromWrenchStamped(const geometry_msgs::WrenchStamped& message)
{
    return Eigen::Vector3d(message.wrench.torque.x, message.wrench.torque.y, message.wrench.torque.z);
}

/**
 * @brief 将 Eigen 三维向量转换为 std::vector。
 * @param value 输入 Eigen 三维向量。
 * @return 三元素数组，顺序为 [x, y, z]。
 */
std::vector<double> vectorToStd(const Eigen::Vector3d& value)
{
    return {value.x(), value.y(), value.z()};
}

/**
 * @brief 将 3x3 矩阵按行主序展开。
 * @param matrix 输入 3x3 矩阵。
 * @return 9 元素数组，顺序为 [r00, r01, r02, r10, ..., r22]。
 */
std::vector<double> matrixToRowMajorStd(const Eigen::Matrix3d& matrix)
{
    std::vector<double> values;
    values.reserve(9);
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            values.push_back(matrix(row, col));
        }
    }
    return values;
}

/**
 * @brief 从 ROS 参数服务器读取固定长度 double 数组。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认值，同时决定期望长度。
 * @param value 输出数组。
 * @return 参数不存在或长度正确时返回 true，长度错误时返回 false。
 */
bool readVectorParam(const ros::NodeHandle& node_handle,
                     const std::string& name,
                     const std::vector<double>& default_value,
                     std::vector<double>* value)
{
    if (!node_handle.getParam(name, *value)) {
        *value = default_value;
        return true;
    }
    if (value->size() != default_value.size()) {
        ROS_ERROR_STREAM("参数 " << node_handle.getNamespace() << "/" << name << " 长度应为 "
                                 << default_value.size());
        return false;
    }
    return true;
}

/**
 * @brief 从 ROS 参数服务器读取三维向量。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认三维向量。
 * @param value 输出 Eigen 三维向量。
 * @return 参数读取成功且长度为 3 时返回 true。
 */
bool readVector3Param(const ros::NodeHandle& node_handle,
                      const std::string& name,
                      const Eigen::Vector3d& default_value,
                      Eigen::Vector3d* value)
{
    std::vector<double> values;
    if (!readVectorParam(node_handle, name, vectorToStd(default_value), &values)) {
        return false;
    }
    *value = Eigen::Vector3d(values[0], values[1], values[2]);
    return true;
}

/**
 * @brief 从 ROS 参数服务器读取 3x3 矩阵。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param default_value 参数不存在时使用的默认矩阵。
 * @param value 输出 Eigen 3x3 矩阵。
 * @return 参数读取成功且长度为 9 时返回 true。
 */
bool readMatrix3Param(const ros::NodeHandle& node_handle,
                      const std::string& name,
                      const Eigen::Matrix3d& default_value,
                      Eigen::Matrix3d* value)
{
    std::vector<double> values;
    if (!readVectorParam(node_handle, name, matrixToRowMajorStd(default_value), &values)) {
        return false;
    }
    *value << values[0], values[1], values[2],
        values[3], values[4], values[5],
        values[6], values[7], values[8];
    return true;
}

}  // 命名空间 transformations
}  // 命名空间 space_assembly_common
