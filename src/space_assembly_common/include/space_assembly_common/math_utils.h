#pragma once

#include <vector>

#include <Eigen/Core>

#include "space_assembly_common/lie_group.h"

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

/**
 * @brief 将 3x3 矩阵按行主序展开。
 * @param matrix 输入 3x3 矩阵。
 * @return 9 元素数组，顺序为 [r00, r01, r02, r10, ..., r22]。
 */
std::vector<double> matrixToRowMajorStd(const Eigen::Matrix3d &matrix);

} // namespace math_utils
} // namespace space_assembly_common
