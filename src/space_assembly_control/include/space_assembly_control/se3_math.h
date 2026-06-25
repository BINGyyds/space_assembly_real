#pragma once

#include <array>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <franka/robot_state.h>
#include <franka_hw/franka_model_interface.h>

namespace space_assembly_control {
namespace math {

constexpr std::size_t kJointDof = 7;
constexpr std::size_t kTaskDof = 6;

using Vector7d = Eigen::Matrix<double, 7, 1>;
using Vector6d = Eigen::Matrix<double, 6, 1>;
using Matrix7d = Eigen::Matrix<double, 7, 7>;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Matrix6x7d = Eigen::Matrix<double, 6, 7>;
using Matrix7x6d = Eigen::Matrix<double, 7, 6>;

/**
 * @brief 每个 1 kHz 控制周期从 Franka state/model handle 整理出的动力学数据。
 */
struct ModelData
{
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    Vector7d q = Vector7d::Zero();
    Vector7d dq = Vector7d::Zero();
    Vector7d coriolis = Vector7d::Zero();
    Vector7d tau_ext = Vector7d::Zero();
    Vector7d tau_commanded = Vector7d::Zero();
    Matrix7d mass = Matrix7d::Identity();
    Matrix6x7d body_jacobian = Matrix6x7d::Zero();
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    Vector6d body_twist = Vector6d::Zero();
};

/**
 * @brief 计算三维向量的反对称矩阵。
 * @param vector 输入三维向量。
 * @return 反对称矩阵，满足 skew(a) * b = a x b。
 */
Eigen::Matrix3d skew(const Eigen::Vector3d& vector);

/**
 * @brief SO(3) 指数映射。
 * @param tangent 旋转向量。
 * @return 对应的旋转矩阵。
 */
Eigen::Matrix3d expSo3(const Eigen::Vector3d& tangent);

/**
 * @brief SO(3) 对数映射。
 * @param rotation 旋转矩阵。
 * @return 对应的旋转向量。
 */
Eigen::Vector3d logSo3(const Eigen::Matrix3d& rotation);

/**
 * @brief SO(3) 指数映射的右微分。
 * @param tangent 旋转向量。
 * @return SO(3) 右微分矩阵，用于误差速度和切空间量转换。
 */
Eigen::Matrix3d dexpSo3(const Eigen::Vector3d& tangent);

/**
 * @brief SO(3) 指数映射右微分的逆。
 * @param tangent 旋转向量。
 * @return SO(3) 右微分逆矩阵。
 */
Eigen::Matrix3d dexpInvSo3(const Eigen::Vector3d& tangent);

/**
 * @brief SE(3) 对数映射。
 * @param transform 齐次变换矩阵。
 * @return 6 维切向量，顺序为 [translation_error, rotation_error]。
 */
Vector6d logSe3(const Eigen::Matrix4d& transform);

/**
 * @brief 计算 SE(3) 伴随矩阵。
 * @param transform 齐次变换矩阵。
 * @return 用于在不同刚体坐标系之间变换 twist 的伴随矩阵。
 */
Matrix6d adjoint(const Eigen::Matrix4d& transform);

/**
 * @brief 计算 se(3) 小伴随矩阵。
 * @param twist 6 维 twist，顺序为 [linear, angular]。
 * @return twist 的 Lie bracket 线性表示矩阵。
 */
Matrix6d littleAdjoint(const Vector6d& twist);

/**
 * @brief SE(3) 指数映射的右微分。
 * @param tangent 6 维 SE(3) 切向量。
 * @return SE(3) 右微分矩阵。
 */
Matrix6d dexpSe3(const Vector6d& tangent);

/**
 * @brief SE(3) 指数映射右微分的逆。
 * @param tangent 6 维 SE(3) 切向量。
 * @return SE(3) 右微分逆矩阵。
 */
Matrix6d dexpInvSe3(const Vector6d& tangent);

/**
 * @brief SE(3) 右微分对时间的导数。
 * @param tangent 6 维 SE(3) 切向量。
 * @param tangent_dot tangent 的时间导数。
 * @return SE(3) 右微分导数矩阵，用于阻抗控制中的误差加速度项。
 */
Matrix6d dexpDotSe3(const Vector6d& tangent, const Vector6d& tangent_dot);

/**
 * @brief 将 7 维 std::array 映射为 Eigen 向量。
 * @param values libfranka 7 维数组。
 * @return Eigen 7 维向量。
 */
Vector7d arrayToVector7(const std::array<double, 7>& values);

/**
 * @brief 将 49 维 std::array 映射为 7x7 矩阵。
 * @param values libfranka 49 维数组。
 * @return Eigen 7x7 矩阵。
 */
Matrix7d arrayToMatrix7(const std::array<double, 49>& values);

/**
 * @brief 将 42 维 std::array 映射为 6x7 矩阵。
 * @param values libfranka 42 维数组。
 * @return Eigen 6x7 矩阵。
 */
Matrix6x7d arrayToMatrix6x7(const std::array<double, 42>& values);

/**
 * @brief 将 16 维 std::array 映射为 4x4 齐次变换矩阵。
 * @param values libfranka 16 维数组，按列主序存储。
 * @return Eigen 4x4 齐次变换矩阵。
 */
Eigen::Matrix4d arrayToMatrix4(const std::array<double, 16>& values);

/**
 * @brief 将 Eigen 7 维向量转为 std::array。
 * @param values Eigen 7 维向量。
 * @return 可传给相关接口的 7 维数组。
 */
std::array<double, 7> vectorToArray7(const Vector7d& values);

/**
 * @brief 从 Franka state/model handle 读取当前控制周期所需模型数据。
 * @param robot_state Franka 当前机器人状态。
 * @param model_handle Franka 模型接口 handle。
 * @return 整理后的关节、动力学、雅可比和末端位姿数据。
 */
ModelData buildModelData(const franka::RobotState& robot_state,
                         franka_hw::FrankaModelHandle& model_handle);

/**
 * @brief 限制相邻控制周期的力矩增量。
 * @param desired 当前周期期望力矩。
 * @param previous 上一周期已命令力矩。
 * @param max_delta_torque 单周期最大力矩变化量；小于等于 0 时不限制。
 * @return 经过力矩变化率限制后的力矩。
 */
Vector7d saturateTorqueRate(const Vector7d& desired,
                            const Vector7d& previous,
                            double max_delta_torque);

/**
 * @brief 对力矩向量做绝对值限幅。
 * @param values 输入力矩向量。
 * @param limit 绝对值上限；小于等于 0 时不限制。
 * @return 限幅后的力矩向量。
 */
Vector7d clampAbs(const Vector7d& values, double limit);

/**
 * @brief 检查力矩向量是否全部为有限值。
 * @param values 输入力矩向量。
 * @return 若不包含 NaN 或 Inf 则返回 true。
 */
bool allFinite(const Vector7d& values);

}  // 命名空间 math
}  // 命名空间 space_assembly_control
