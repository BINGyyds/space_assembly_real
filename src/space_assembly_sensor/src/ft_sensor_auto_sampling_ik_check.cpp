#include <pinocchio/fwd.hpp>

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <XmlRpcValue.h>
#include <ros/ros.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_model/robot_model.h>

namespace {

namespace lie_group = space_assembly_common::lie_group;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

using space_assembly_model::InverseKinematicsOptions;
using space_assembly_model::RobotModel;
using space_assembly_model::RobotModelConfig;
using space_assembly_model::Vector7d;

/**
 * @brief 将 XmlRpc 数值转换为 double。
 * @param value XmlRpc 参数值。
 * @param number 输出数值。
 * @return 类型是 int 或 double 时返回 true。
 */
bool xmlRpcNumber(XmlRpc::XmlRpcValue value, double* number)
{
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
        *number = static_cast<int>(value);
        return true;
    }
    if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
        *number = static_cast<double>(value);
        return true;
    }
    return false;
}

/**
 * @brief 根据 Franka arm_id 生成 7 个 URDF 关节名。
 * @param arm_id Franka arm 前缀，通常为 panda。
 * @return arm_id_joint1 到 arm_id_joint7。
 */
std::vector<std::string> jointNamesFromArmId(const std::string& arm_id)
{
    std::vector<std::string> joint_names;
    joint_names.reserve(7);
    for (int index = 1; index <= 7; ++index) {
        joint_names.push_back(arm_id + "_joint" + std::to_string(index));
    }
    return joint_names;
}

/**
 * @brief 读取 7 维关节角参数。
 * @param node_handle 参数所在 NodeHandle。
 * @param name 参数名。
 * @param value 输出 7 维关节角。
 * @return 参数存在且长度正确时返回 true。
 */
bool readVector7Param(const ros::NodeHandle& node_handle, const std::string& name, Vector7d* value)
{
    std::vector<double> raw;
    if (!transformations::readVectorParam(node_handle, name, std::vector<double>(7, 0.0), &raw)) {
        return false;
    }
    for (Eigen::Index index = 0; index < value->size(); ++index) {
        (*value)[index] = raw[static_cast<std::size_t>(index)];
    }
    return true;
}

/**
 * @brief 读取 attachment 相对目标列表。
 * @param node_handle 参数所在 NodeHandle。
 * @param targets 输出目标列表。
 * @return 参数格式正确时返回 true。
 */
bool readTargetDeltas(const ros::NodeHandle& node_handle, std::vector<lie_group::Vector6d>* targets)
{
    XmlRpc::XmlRpcValue target_list;
    if (!node_handle.getParam("relative_delta_body_list", target_list)) {
        ROS_ERROR("ft_sensor_auto_sampling_ik_check: missing targets/relative_delta_body_list");
        return false;
    }

    if (target_list.getType() != XmlRpc::XmlRpcValue::TypeArray) {
        ROS_ERROR("ft_sensor_auto_sampling_ik_check: targets/relative_delta_body_list must be a list");
        return false;
    }

    targets->clear();
    for (int target_index = 0; target_index < target_list.size(); ++target_index) {
        XmlRpc::XmlRpcValue row = target_list[target_index];
        if (row.getType() != XmlRpc::XmlRpcValue::TypeArray || row.size() != 6) {
            ROS_ERROR_STREAM("ft_sensor_auto_sampling_ik_check: target " << target_index << " must contain 6 numbers");
            return false;
        }

        lie_group::Vector6d delta = lie_group::Vector6d::Zero();
        for (int value_index = 0; value_index < row.size(); ++value_index) {
            double number = 0.0;
            if (!xmlRpcNumber(row[value_index], &number)) {
                ROS_ERROR_STREAM("ft_sensor_auto_sampling_ik_check: target " << target_index
                                                                             << " contains non-number value");
                return false;
            }
            delta[value_index] = number;
        }
        targets->push_back(delta);
    }
    return !targets->empty();
}

/**
 * @brief 计算两个 7 维关节角之间的最大绝对差。
 * @param lhs 第一个关节角。
 * @param rhs 第二个关节角。
 * @return 最大绝对差，单位 rad。
 */
double maxJointDelta(const Vector7d& lhs, const Vector7d& rhs)
{
    double max_delta = 0.0;
    for (Eigen::Index index = 0; index < lhs.size(); ++index) {
        max_delta = std::max(max_delta, std::abs(lhs[index] - rhs[index]));
    }
    return max_delta;
}

}  // 匿名命名空间

/**
 * @brief FT sensor 自动采样目标离线 IK 检查入口。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 全部目标 IK 成功返回 0，否则返回非零。
 */
int main(int argc, char** argv)
{
    ros::init(argc, argv, "ft_sensor_auto_sampling_ik_check");
    ros::NodeHandle private_nh("~");
    ros::NodeHandle config_nh("/ft_sensor_auto_sampler");

    ros::NodeHandle model_nh(config_nh, "model");
    ros::NodeHandle frames_nh(config_nh, "frames");
    ros::NodeHandle tcp_nh(frames_nh, "tcp");
    ros::NodeHandle ik_nh(config_nh, "ik");
    ros::NodeHandle targets_nh(config_nh, "targets");
    ros::NodeHandle ik_check_nh(config_nh, "ik_check");

    std::string urdf_param;
    std::string arm_id;
    std::string base_frame;
    std::string end_effector_frame;
    std::vector<std::string> joint_names;
    model_nh.param<std::string>("urdf_param", urdf_param, "/pinocchio_robot_description");
    model_nh.param<std::string>("arm_id", arm_id, "panda");
    model_nh.param<std::string>("base_frame", base_frame, "panda_link0");
    model_nh.param<std::string>("end_effector_frame", end_effector_frame, "panda_link7");
    if (!model_nh.getParam("joint_names", joint_names)) {
        joint_names = jointNamesFromArmId(arm_id);
    }

    std::string urdf_xml;
    if (!ros::param::get(urdf_param, urdf_xml) || urdf_xml.empty()) {
        ROS_FATAL_STREAM("ft_sensor_auto_sampling_ik_check: missing URDF param " << urdf_param);
        return 1;
    }

    tcp_frame::TcpFrameConfig tcp_config;
    if (!tcp_frame::readTcpFrameParameters(tcp_nh, &tcp_config)) {
        return 1;
    }

    InverseKinematicsOptions ik_options;
    ik_nh.param("max_iterations", ik_options.max_iterations, 150);
    ik_nh.param("tolerance", ik_options.tolerance, 1.0e-5);
    ik_nh.param("damping", ik_options.damping, 1.0e-6);
    ik_nh.param("step_size", ik_options.step_size, 0.5);

    Vector7d start_joint_position = Vector7d::Zero();
    if (!readVector7Param(ik_check_nh, "start_joint_position", &start_joint_position)) {
        return 1;
    }

    std::vector<lie_group::Vector6d> target_deltas;
    if (!readTargetDeltas(targets_nh, &target_deltas)) {
        return 1;
    }

    RobotModelConfig robot_model_config;
    robot_model_config.urdf_xml = urdf_xml;
    robot_model_config.arm_id = arm_id;
    robot_model_config.joint_names = joint_names;
    robot_model_config.base_frame = base_frame;
    robot_model_config.end_effector_frame = end_effector_frame;
    RobotModel robot_model(robot_model_config);

    const Eigen::Matrix4d transform_base_ee_start = robot_model.forwardKinematics(start_joint_position);
    const Eigen::Matrix4d transform_base_tcp_start =
        tcp_frame::transformBaseTcp(transform_base_ee_start, tcp_config.transform_ee_tcp);
    const Eigen::Matrix4d transform_tcp_ee = tcp_config.transform_ee_tcp.inverse();

    ROS_INFO_STREAM("ft_sensor_auto_sampling_ik_check: target count = " << target_deltas.size());
    ROS_INFO_STREAM("ft_sensor_auto_sampling_ik_check: start q = " << start_joint_position.transpose());

    bool all_success = true;
    Vector7d seed = start_joint_position;
    for (std::size_t target_index = 0; target_index < target_deltas.size(); ++target_index) {
        const Eigen::Matrix4d transform_base_tcp_target =
            transform_base_tcp_start * lie_group::expTransform(target_deltas[target_index]);
        const Eigen::Matrix4d transform_base_ee_target = transform_base_tcp_target * transform_tcp_ee;

        Vector7d solution = Vector7d::Zero();
        double final_error = 0.0;
        const bool success =
            robot_model.inverseKinematics(transform_base_ee_target, seed, ik_options, &solution, &final_error);
        const double joint_delta = maxJointDelta(solution, seed);
        if (success) {
            ROS_INFO_STREAM("target " << target_index << " OK, error = " << final_error
                                      << ", max dq = " << joint_delta << ", q = " << solution.transpose());
            seed = solution;
        } else {
            ROS_ERROR_STREAM("target " << target_index << " FAILED, error = " << final_error
                                       << ", max dq = " << joint_delta << ", q = " << solution.transpose());
            all_success = false;
        }
    }

    if (!all_success) {
        ROS_FATAL("ft_sensor_auto_sampling_ik_check: at least one target failed IK");
        return 1;
    }

    ROS_INFO("ft_sensor_auto_sampling_ik_check: all targets solved");
    return 0;
}
