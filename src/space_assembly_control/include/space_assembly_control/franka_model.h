#pragma once

#include <array>
#include <cstddef>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <franka/robot_state.h>
#include <franka_hw/franka_model_interface.h>
#include <space_assembly_common/lie_group.h>

namespace space_assembly_control {
namespace math {

constexpr std::size_t kJointDof = 7;
constexpr std::size_t kTaskDof = space_assembly_common::lie_group::kTaskDof;

using Vector7d = Eigen::Matrix<double, 7, 1>;
using Vector6d = space_assembly_common::lie_group::Vector6d;
using Matrix7d = Eigen::Matrix<double, 7, 7>;
using Matrix6d = space_assembly_common::lie_group::Matrix6d;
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
    Matrix6x7d jacobian = Matrix6x7d::Zero();
    Matrix6x7d body_jacobian = Matrix6x7d::Zero();
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    Vector6d twist = Vector6d::Zero();
    Vector6d body_twist = Vector6d::Zero();
    bool robot_mode_move = false;
    bool has_robot_error = false;
    double control_command_success_rate = 1.0;
};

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
 * @return 整理后的关节、动力学、O_T_EE body Jacobian 和末端位姿数据。
 */
ModelData buildModelData(const franka::RobotState& robot_state,
                         franka_hw::FrankaModelHandle& model_handle);

/**
 * @brief 将 O_T_EE 模型数据转换到固定 TCP 坐标系。
 * @param ee_model_data Franka kEndEffector/O_T_EE 下的模型数据。
 * @param transform_ee_tcp O_T_EE 到 TCP 的固定变换 T_E_T。
 * @return pose、body Jacobian 和 body twist 均表达在 TCP 下的模型数据。
 */
ModelData transformModelDataToTcp(const ModelData& ee_model_data,
                                  const Eigen::Matrix4d& transform_ee_tcp);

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

/**
 * @brief 检查控制周期模型数据及其健康标量是否全部为有限值。
 */
bool allFinite(const ModelData& data) noexcept;

}  // 命名空间 math
}  // 命名空间 space_assembly_control
