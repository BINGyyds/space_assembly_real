#pragma once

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
Eigen::Matrix3d skew(const Eigen::Vector3d& vector);

/**
 * @brief 旋转指数映射。
 * @param tangent 旋转向量。
 * @return 对应的旋转矩阵。
 */
Eigen::Matrix3d expRotation(const Eigen::Vector3d& tangent);

/**
 * @brief 旋转对数映射。
 * @param rotation 旋转矩阵。
 * @return 对应的旋转向量。
 */
Eigen::Vector3d logRotation(const Eigen::Matrix3d& rotation);

/**
 * @brief 旋转指数映射的右微分。
 * @param tangent 旋转向量。
 * @return 旋转右微分矩阵，用于误差速度和切空间量转换。
 */
Eigen::Matrix3d dexpRotation(const Eigen::Vector3d& tangent);

/**
 * @brief 旋转指数映射右微分的逆。
 * @param tangent 旋转向量。
 * @return 旋转右微分逆矩阵。
 */
Eigen::Matrix3d dexpInvRotation(const Eigen::Vector3d& tangent);

/**
 * @brief 刚体位姿对数映射。
 * @param transform 齐次变换矩阵。
 * @return 6 维切向量，顺序为 [translation_error, rotation_error]。
 */
Vector6d logTransform(const Eigen::Matrix4d& transform);

/**
 * @brief 刚体位姿指数映射。
 * @param tangent 6 维切向量，顺序为 [translation, rotation]。
 * @return 对应的齐次变换矩阵。
 */
Eigen::Matrix4d expTransform(const Vector6d& tangent);

/**
 * @brief 计算刚体位姿伴随矩阵。
 * @param transform 齐次变换矩阵。
 * @return 用于在不同刚体坐标系之间变换 twist 的伴随矩阵。
 */
Matrix6d adjoint(const Eigen::Matrix4d& transform);

/**
 * @brief 计算李代数小伴随矩阵。
 * @param twist 6 维 twist，顺序为 [linear, angular]。
 * @return twist 的 Lie bracket 线性表示矩阵。
 */
Matrix6d littleAdjoint(const Vector6d& twist);

/**
 * @brief 刚体位姿指数映射的右微分。
 * @param tangent 6 维 刚体位姿切向量。
 * @return 刚体位姿右微分矩阵。
 */
Matrix6d dexpTransform(const Vector6d& tangent);

/**
 * @brief 刚体位姿指数映射右微分的逆。
 * @param tangent 6 维 刚体位姿切向量。
 * @return 刚体位姿右微分逆矩阵。
 */
Matrix6d dexpInvTransform(const Vector6d& tangent);

/**
 * @brief 刚体位姿右微分对时间的导数。
 * @param tangent 6 维 刚体位姿切向量。
 * @param tangent_dot tangent 的时间导数。
 * @return 刚体位姿右微分导数矩阵，用于阻抗控制中的误差加速度项。
 */
Matrix6d dexpDotTransform(const Vector6d& tangent, const Vector6d& tangent_dot);

}  // 命名空间 lie_group
}  // 命名空间 space_assembly_common
