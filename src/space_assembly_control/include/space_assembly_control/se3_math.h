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

Eigen::Matrix3d skew(const Eigen::Vector3d& vector);
Eigen::Matrix3d expSo3(const Eigen::Vector3d& tangent);
Eigen::Vector3d logSo3(const Eigen::Matrix3d& rotation);
Eigen::Matrix3d dexpSo3(const Eigen::Vector3d& tangent);
Eigen::Matrix3d dexpInvSo3(const Eigen::Vector3d& tangent);
Vector6d logSe3(const Eigen::Matrix4d& transform);
Matrix6d adjoint(const Eigen::Matrix4d& transform);
Matrix6d littleAdjoint(const Vector6d& twist);
Matrix6d dexpSe3(const Vector6d& tangent);
Matrix6d dexpInvSe3(const Vector6d& tangent);
Matrix6d dexpDotSe3(const Vector6d& tangent, const Vector6d& tangent_dot);

Vector7d arrayToVector7(const std::array<double, 7>& values);
Matrix7d arrayToMatrix7(const std::array<double, 49>& values);
Matrix6x7d arrayToMatrix6x7(const std::array<double, 42>& values);
Eigen::Matrix4d arrayToMatrix4(const std::array<double, 16>& values);
std::array<double, 7> vectorToArray7(const Vector7d& values);

ModelData buildModelData(const franka::RobotState& robot_state,
                         franka_hw::FrankaModelHandle& model_handle);
Vector7d saturateTorqueRate(const Vector7d& desired,
                            const Vector7d& previous,
                            double max_delta_torque);
Vector7d clampAbs(const Vector7d& values, double limit);
bool allFinite(const Vector7d& values);

}  // 命名空间 math
}  // 命名空间 space_assembly_control
