#pragma once

// 李群、通用数学、TCP 坐标系与 ROS 几何转换。
#include <cstddef>

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace space_assembly_common {
namespace lie_group {

constexpr std::size_t kTaskDof = 6;

using Vector6d = Eigen::Matrix<double, 6, 1>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;

/**
 * @brief 计算三维向量的反对称矩阵。
 * @param vector 输入三维向量。
 * @return 反对称矩阵，满足 skew(a) * b = a x b。
 */
Eigen::Matrix3d skew(const Eigen::Vector3d &vector);

/**
 * @brief 旋转指数映射。
 * @param tangent 旋转向量。
 * @return 对应的旋转矩阵。
 */
Eigen::Matrix3d expRotation(const Eigen::Vector3d &tangent);

/**
 * @brief 旋转对数映射。
 * @param rotation 旋转矩阵。
 * @return 对应的旋转向量。
 */
Eigen::Vector3d logRotation(const Eigen::Matrix3d &rotation);

/**
 * @brief 旋转指数映射的右微分。
 * @param tangent 旋转向量。
 * @return 旋转右微分矩阵，用于误差速度和切空间量转换。
 */
Eigen::Matrix3d dexpRotation(const Eigen::Vector3d &tangent);

/**
 * @brief 旋转指数映射右微分的逆。
 * @param tangent 旋转向量。
 * @return 旋转右微分逆矩阵。
 */
Eigen::Matrix3d dexpInvRotation(const Eigen::Vector3d &tangent);

/**
 * @brief 刚体位姿对数映射。
 * @param transform 齐次变换矩阵。
 * @return 6 维切向量，顺序为 [translation_error, rotation_error]。
 */
Vector6d logTransform(const Eigen::Matrix4d &transform);

/**
 * @brief 刚体位姿指数映射。
 * @param tangent 6 维切向量，顺序为 [translation, rotation]。
 * @return 对应的齐次变换矩阵。
 */
Eigen::Matrix4d expTransform(const Vector6d &tangent);

/**
 * @brief 计算刚体位姿伴随矩阵。
 * @param transform 齐次变换矩阵。
 * @return 用于在不同刚体坐标系之间变换 twist 的伴随矩阵。
 */
Matrix6d adjoint(const Eigen::Matrix4d &transform);

/**
 * @brief 计算李代数小伴随矩阵。
 * @param twist 6 维 twist，顺序为 [linear, angular]。
 * @return twist 的 Lie bracket 线性表示矩阵。
 */
Matrix6d littleAdjoint(const Vector6d &twist);

/**
 * @brief 刚体位姿指数映射的右微分。
 * @param tangent 6 维 刚体位姿切向量。
 * @return 刚体位姿右微分矩阵。
 */
Matrix6d dexpTransform(const Vector6d &tangent);

/**
 * @brief 刚体位姿指数映射右微分的逆。
 * @param tangent 6 维 刚体位姿切向量。
 * @return 刚体位姿右微分逆矩阵。
 */
Matrix6d dexpInvTransform(const Vector6d &tangent);

/**
 * @brief 刚体位姿右微分对时间的导数。
 * @param tangent 6 维 刚体位姿切向量。
 * @param tangent_dot tangent 的时间导数。
 * @return 刚体位姿右微分导数矩阵，用于阻抗控制中的误差加速度项。
 */
Matrix6d dexpDotTransform(const Vector6d &tangent, const Vector6d &tangent_dot);

} // namespace lie_group
} // namespace space_assembly_common

#include <vector>

#include <Eigen/Core>

namespace space_assembly_common {
namespace math_utils {

/**
 * @brief 将角度归一化到 [-pi, pi)。
 * @param angle 输入角度，单位 rad。
 * @return 归一化后的角度。
 */
double normalizeAngle(double angle);

/**
 * @brief 构造平移/转动分块一致的 6 维任务空间向量。
 * @param translation 前三维平移项取值。
 * @param rotation 后三维转动项取值。
 * @return 顺序为 [x, y, z, rx, ry, rz] 的 6 维向量。
 */
lie_group::Vector6d taskVector(double translation, double rotation);

/**
 * @brief 由 6 维对角线向量构造 6x6 对角矩阵。
 * @param diagonal 对角线元素。
 * @return 对角矩阵。
 */
lie_group::Matrix6d diagonalMatrix(const lie_group::Vector6d &diagonal);

/**
 * @brief 按元素执行对称绝对值限幅。
 * @param values 输入向量。
 * @param limits 每一维绝对值上限；非正或非有限值表示该维不限制。
 * @return 限幅后的向量。
 */
lie_group::Vector6d clampAbs(const lie_group::Vector6d &values,
                             const lie_group::Vector6d &limits);

/**
 * @brief 在确认输入有限且限值非负后，按元素执行对称绝对值限幅。
 * @param values 输入向量。
 * @param limits 每一维绝对值上限；零会把对应维夹为零。
 * @param output 成功时写入限幅结果；失败时保持不变。
 * @return 输入、限值和输出指针有效时返回 true，否则返回 false。
 */
bool clampAbsFinite(const lie_group::Vector6d &values,
                    const lie_group::Vector6d &limits,
                    lie_group::Vector6d *output);

/**
 * @brief 将 Eigen 三维向量转换为 std::vector。
 * @param value 输入 Eigen 三维向量。
 * @return 三元素数组，顺序为 [x, y, z]。
 */
std::vector<double> vectorToStd(const Eigen::Vector3d &value);

} // namespace math_utils
} // namespace space_assembly_common

#include <string>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <xmlrpcpp/XmlRpcValue.h>

namespace ros {
class NodeHandle;
}

namespace space_assembly_common {
namespace tcp_frame {

/**
 * @brief TCP 坐标系配置。
 *
 * 本仓库约定 Franka 硬件接口直接给出的末端坐标系为 {E}=O_T_EE，
 * 实际任务 TCP 为 {A}=attachment。transform_ee_tcp 表示 ^E_A T。
 */
struct TcpFrameConfig {
  std::string frame_id = "attachment";
  Eigen::Matrix4d transform_ee_tcp = Eigen::Matrix4d::Identity();
};

/**
 * 严格解析 TCP 配置，不补默认值。
 * 必须同时提供 tcp_frame_id、rotation_ee_tcp 和 position_ee_tcp；数值必须有限，
 * 旋转矩阵必须满足仓库的 SO(3) 容差。失败时不修改输出。
 */
bool parseRequiredTcpFrameParameters(const XmlRpc::XmlRpcValue &value,
                                     TcpFrameConfig *config,
                                     std::string *detail);

/**
 * 一次性读取并严格解析 TCP 配置根；参数缺失或非法时不修改输出。
 */
bool readRequiredTcpFrameParameters(const ros::NodeHandle &node_handle,
                                    TcpFrameConfig *config,
                                    std::string *detail);

/**
 * @brief 将 ^B_E T 转换为 ^B_A T。
 * @param transform_base_ee Franka Base 到 {E} 的齐次变换。
 * @param transform_ee_tcp {E} 到 attachment {A} 的固定齐次变换。
 * @return Franka Base 到 attachment {A} 的齐次变换。
 */
Eigen::Matrix4d transformBaseTcp(const Eigen::Matrix4d &transform_base_ee,
                                 const Eigen::Matrix4d &transform_ee_tcp);

} // namespace tcp_frame
} // namespace space_assembly_common

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/Accel.h>
#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Twist.h>
#include <geometry_msgs/Wrench.h>
#include <geometry_msgs/WrenchStamped.h>

namespace space_assembly_common {
namespace transformations {

/**
 * @brief 将 FrankaState::O_T_EE 数组转换为 Eigen 齐次变换矩阵。
 * @param values Franka state 中按列主序存储的 4x4 末端位姿数组。
 * @return Eigen 4x4 齐次变换矩阵。
 */
Eigen::Matrix4d
transformFromFrankaArray(const franka_msgs::FrankaState::_O_T_EE_type &values);

/**
 * @brief 将 Eigen 齐次变换转换为 ROS Pose。
 * @param transform Eigen 4x4 齐次变换矩阵。
 * @return ROS Pose，四元数已归一化。
 */
geometry_msgs::Pose poseFromTransform(const Eigen::Matrix4d &transform);

/**
 * @brief 将 ROS Pose 转为 Eigen 齐次变换矩阵。
 * @param pose ROS Pose 消息字段。
 * @return Eigen 4x4 齐次变换矩阵。
 */
Eigen::Matrix4d transformFromPose(const geometry_msgs::Pose &pose);

/**
 * @brief 将 ROS Twist 转为内部 6 维向量。
 * @param twist ROS Twist 消息字段。
 * @return 顺序为 [linear, angular] 的 6 维向量。
 */
lie_group::Vector6d vectorFromTwist(const geometry_msgs::Twist &twist);

/**
 * @brief 将 ROS Accel 转为内部 6 维向量。
 * @param acceleration ROS Accel 消息字段。
 * @return 顺序为 [linear, angular] 的 6 维向量。
 */
lie_group::Vector6d vectorFromAccel(const geometry_msgs::Accel &acceleration);

/**
 * @brief 将 ROS Wrench 转为内部 6 维向量。
 * @param wrench ROS Wrench 消息字段。
 * @return 顺序为 [force, torque] 的 6 维向量。
 */
lie_group::Vector6d vectorFromWrench(const geometry_msgs::Wrench &wrench);

/**
 * @brief 将 source frame 下的 wrench 转换到 target frame。
 * @param transform_target_source source frame 到 target frame 的齐次变换。
 * @param wrench_source 作用在 source 原点、表达在 source frame 的 [force,
 * torque]。
 * @return 作用在 target 原点、表达在 target frame 的 [force, torque]。
 */
lie_group::Vector6d
wrenchInTargetFrame(const Eigen::Matrix4d &transform_target_source,
                    const lie_group::Vector6d &wrench_source);

/**
 * @brief 从 WrenchStamped 中取出三维力。
 * @param message 原始六维力消息。
 * @return 消息 frame 下的三维力。
 */
Eigen::Vector3d
forceFromWrenchStamped(const geometry_msgs::WrenchStamped &message);

/**
 * @brief 从 WrenchStamped 中取出三维力矩。
 * @param message 原始六维力消息。
 * @return 消息 frame 下的三维力矩。
 */
Eigen::Vector3d
torqueFromWrenchStamped(const geometry_msgs::WrenchStamped &message);

/**
 * @brief 对两个齐次变换做几何插值。
 * @param start 起点齐次变换。
 * @param end 终点齐次变换。
 * @param alpha 插值比例，函数内部裁剪到 [0, 1]。
 * @return 平移线性插值、姿态球面插值后的齐次变换。
 */
Eigen::Matrix4d interpolateTransform(const Eigen::Matrix4d &start,
                                     const Eigen::Matrix4d &end, double alpha);

/**
 * @brief 将旋转矩阵转换为 ZYX 欧拉角。
 * @param rotation 旋转矩阵，满足 R = Rz(yaw) * Ry(pitch) * Rx(roll)。
 * @return [roll, pitch, yaw]，单位 rad。
 */
Eigen::Vector3d rollPitchYawZyx(const Eigen::Matrix3d &rotation);

/**
 * @brief 将 world/base 表达的 TCP 几何速度转换到 TCP body frame。
 * @param transform_world_body TCP 在 world/base 下的位姿。
 * @param world_twist [TCP 原点线速度, 角速度]，均表达在 world/base 下。
 * @return [TCP 原点线速度, 角速度]，均表达在 TCP body frame 下。
 */
lie_group::Vector6d
bodyGeometricTwistFromWorld(const Eigen::Matrix4d &transform_world_body,
                            const lie_group::Vector6d &world_twist);

/**
 * @brief 将 TCP body frame 表达的几何速度转换到 world/base frame。
 * @param transform_world_body TCP 在 world/base 下的位姿。
 * @param body_twist [TCP 原点线速度, 角速度]，均表达在 TCP body frame 下。
 * @return [TCP 原点线速度, 角速度]，均表达在 world/base 下。
 */
lie_group::Vector6d
worldGeometricTwistFromBody(const Eigen::Matrix4d &transform_world_body,
                            const lie_group::Vector6d &body_twist);

/**
 * @brief 将 TCP body frame 表达的几何加速度转换到 world/base frame。
 * @param transform_world_body TCP 在 world/base 下的位姿。
 * @param body_twist [TCP 原点线速度, 角速度]，均表达在 TCP body frame 下。
 * @param body_acceleration [body 线加速度, body 角加速度]；线加速度采用
 *        a_body = R^T * p_ddot - omega_body x v_body 的约定。
 * @return [TCP 原点线加速度, 角加速度]，均表达在 world/base 下。
 */
lie_group::Vector6d worldGeometricAccelerationFromBody(
    const Eigen::Matrix4d &transform_world_body,
    const lie_group::Vector6d &body_twist,
    const lie_group::Vector6d &body_acceleration);

} // namespace transformations
} // namespace space_assembly_common
