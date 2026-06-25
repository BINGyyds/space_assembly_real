#include "space_assembly_control/se3_math.h"

#include <algorithm>
#include <cmath>

namespace space_assembly_control {
namespace math {

namespace {

constexpr double kNearZero = 1.0e-6;

bool nearZero(double value)
{
    return std::abs(value) < kNearZero;
}

Eigen::Matrix3d bracket(const Eigen::Vector3d& a, const Eigen::Vector3d& b)
{
    return skew(a) * skew(b) + skew(b) * skew(a);
}

Eigen::Matrix3d cXi(const Eigen::Vector3d& xi, const Eigen::Vector3d& eta)
{
    const double theta = xi.norm();
    const Eigen::Matrix3d eta_hat = skew(eta);
    if (nearZero(theta)) {
        return 0.5 * eta_hat;
    }

    const Eigen::Matrix3d xi_hat = skew(xi);
    const Eigen::Matrix3d xi_hat_sq = xi_hat * xi_hat;
    const Eigen::Matrix3d eta_xi = bracket(eta, xi);
    const double s = 2.0 * std::sin(0.5 * theta) / theta;
    const double c = std::cos(0.5 * theta);
    const double alpha = s * c;
    const double beta = s * s;
    const double xi_dot_eta = xi.dot(eta);
    const double theta_sq = theta * theta;

    return 0.5 * beta * eta_hat +
           ((1.0 - alpha) / theta_sq) * eta_xi +
           ((alpha - beta) / theta_sq) * xi_dot_eta * xi_hat -
           (1.0 / theta_sq) * (3.0 * (1.0 - alpha) / theta_sq - 0.5 * beta) *
           xi_dot_eta * xi_hat_sq;
}

Eigen::Matrix3d dXi(const Eigen::Vector3d& xi, const Eigen::Vector3d& eta)
{
    const double theta = xi.norm();
    const Eigen::Matrix3d eta_hat = skew(eta);
    if (nearZero(theta)) {
        return -0.5 * eta_hat;
    }

    const Eigen::Matrix3d xi_hat = skew(xi);
    const Eigen::Matrix3d xi_hat_sq = xi_hat * xi_hat;
    const Eigen::Matrix3d eta_xi = bracket(eta, xi);
    const double beta = 2.0 * (1.0 - std::cos(theta)) / (theta * theta);
    const double gamma = (theta / 2.0) / std::tan(theta / 2.0);
    const double factor_gamma = (1.0 / theta - 0.5 / std::tan(theta / 2.0)) / theta;
    const double xi_dot_eta = xi.dot(eta);

    return -0.5 * eta_hat +
           factor_gamma * eta_xi +
           (1.0 / (theta * theta)) * ((1.0 / beta + gamma - 2.0) / (theta * theta)) *
           xi_dot_eta * xi_hat_sq;
}

Eigen::Matrix3d cDotXi(const Eigen::Vector3d& xi,
                       const Eigen::Vector3d& xi_dot,
                       const Eigen::Vector3d& eta,
                       const Eigen::Vector3d& eta_dot)
{
    const double theta = xi.norm();
    if (nearZero(theta)) {
        return 0.5 * skew(eta_dot) + (1.0 / 6.0) * bracket(xi_dot, eta);
    }

    const Eigen::Matrix3d xi_hat = skew(xi);
    const Eigen::Matrix3d xi_hat_sq = xi_hat * xi_hat;
    const double theta_sq = theta * theta;
    const double xi_dot_xi = xi.dot(xi_dot);
    const double s = 2.0 * std::sin(0.5 * theta) / theta;
    const double c = std::cos(0.5 * theta);
    const double alpha = s * c;
    const double beta = s * s;
    const double gamma_1 = (1.0 - alpha) / theta_sq;
    const double gamma_2 = (alpha - beta) / theta_sq;
    const double gamma_3 = (0.5 * beta - 3.0 * gamma_1) / theta_sq;
    const double zeta_eta = xi.dot(eta) * xi_dot_xi / theta_sq;
    const double delta_0 = xi_dot.dot(eta) + xi.dot(eta_dot);
    const Eigen::Matrix3d delta_1 =
        xi.dot(eta) * skew(xi_dot) + xi_dot_xi * skew(eta) + (delta_0 - 4.0 * zeta_eta) * xi_hat;
    const Eigen::Matrix3d delta_2 =
        xi.dot(eta) * bracket(xi, xi_dot) + xi_dot_xi * bracket(xi, eta) +
        (delta_0 - 5.0 * zeta_eta) * xi_hat_sq;

    return 0.5 * beta * (skew(eta_dot) - zeta_eta * xi_hat) +
           gamma_1 * (bracket(eta_dot, xi) + bracket(eta, xi_dot) + zeta_eta * xi_hat) +
           gamma_2 * (delta_1 + zeta_eta * xi_hat_sq) +
           gamma_3 * delta_2;
}

}  // 匿名命名空间

Eigen::Matrix3d skew(const Eigen::Vector3d& vector)
{
    Eigen::Matrix3d matrix;
    matrix << 0.0, -vector.z(), vector.y(),
        vector.z(), 0.0, -vector.x(),
        -vector.y(), vector.x(), 0.0;
    return matrix;
}

Eigen::Matrix3d expSo3(const Eigen::Vector3d& tangent)
{
    const double theta = tangent.norm();
    if (theta < 1.0e-7) {
        return Eigen::Matrix3d::Identity();
    }

    const double s = 2.0 * std::sin(0.5 * theta) / theta;
    const double c = std::cos(0.5 * theta);
    const double alpha = s * c;
    const double beta = s * s;
    const Eigen::Matrix3d tangent_hat = skew(tangent);
    return Eigen::Matrix3d::Identity() + alpha * tangent_hat + 0.5 * beta * tangent_hat * tangent_hat;
}

Eigen::Vector3d logSo3(const Eigen::Matrix3d& rotation)
{
    double acos_input = (rotation.trace() - 1.0) / 2.0;
    acos_input = std::max(-1.0, std::min(1.0, acos_input));
    if (acos_input >= 1.0) {
        return Eigen::Vector3d::Zero();
    }

    constexpr double kPi = 3.14159265358979323846;
    if (acos_input <= -1.0) {
        Eigen::Vector3d axis = Eigen::Vector3d::UnitX();
        if (!nearZero(1.0 + rotation(2, 2))) {
            axis = (1.0 / std::sqrt(2.0 * (1.0 + rotation(2, 2)))) *
                   Eigen::Vector3d(rotation(0, 2), rotation(1, 2), 1.0 + rotation(2, 2));
        } else if (!nearZero(1.0 + rotation(1, 1))) {
            axis = (1.0 / std::sqrt(2.0 * (1.0 + rotation(1, 1)))) *
                   Eigen::Vector3d(rotation(0, 1), 1.0 + rotation(1, 1), rotation(2, 1));
        } else {
            axis = (1.0 / std::sqrt(2.0 * (1.0 + rotation(0, 0)))) *
                   Eigen::Vector3d(1.0 + rotation(0, 0), rotation(1, 0), rotation(2, 0));
        }
        return kPi * axis;
    }

    const double theta = std::acos(acos_input);
    const Eigen::Matrix3d xi_hat = (theta / (2.0 * std::sin(theta))) * (rotation - rotation.transpose());
    return Eigen::Vector3d(xi_hat(2, 1), xi_hat(0, 2), xi_hat(1, 0));
}

Eigen::Matrix3d dexpSo3(const Eigen::Vector3d& tangent)
{
    const double theta = tangent.norm();
    if (theta < 1.0e-7) {
        return Eigen::Matrix3d::Identity();
    }

    const double s = 2.0 * std::sin(0.5 * theta) / theta;
    const double c = std::cos(0.5 * theta);
    const double alpha = s * c;
    const double beta = s * s;
    const Eigen::Matrix3d tangent_hat = skew(tangent);
    const Eigen::Matrix3d tangent_hat_sq = tangent_hat * tangent_hat;
    return Eigen::Matrix3d::Identity() + 0.5 * beta * tangent_hat +
           ((1.0 - alpha) / (theta * theta)) * tangent_hat_sq;
}

Eigen::Matrix3d dexpInvSo3(const Eigen::Vector3d& tangent)
{
    const double theta = tangent.norm();
    if (nearZero(theta)) {
        return Eigen::Matrix3d::Identity();
    }

    const Eigen::Matrix3d tangent_hat = skew(tangent);
    const Eigen::Matrix3d tangent_hat_sq = tangent_hat * tangent_hat;
    const double factor = (1.0 / theta - 0.5 / std::tan(theta / 2.0)) / theta;
    return Eigen::Matrix3d::Identity() - 0.5 * tangent_hat + factor * tangent_hat_sq;
}

Vector6d logSe3(const Eigen::Matrix4d& transform)
{
    Vector6d tangent = Vector6d::Zero();
    const Eigen::Vector3d xi = logSo3(transform.block<3, 3>(0, 0));
    const Eigen::Vector3d translation = transform.block<3, 1>(0, 3);
    tangent.head<3>() = nearZero(xi.norm()) ? translation : dexpInvSo3(xi) * translation;
    tangent.tail<3>() = xi;
    return tangent;
}

Matrix6d adjoint(const Eigen::Matrix4d& transform)
{
    Matrix6d matrix = Matrix6d::Zero();
    const Eigen::Matrix3d rotation = transform.block<3, 3>(0, 0);
    const Eigen::Vector3d translation = transform.block<3, 1>(0, 3);
    matrix.topLeftCorner<3, 3>() = rotation;
    matrix.topRightCorner<3, 3>() = skew(translation) * rotation;
    matrix.bottomRightCorner<3, 3>() = rotation;
    return matrix;
}

Matrix6d littleAdjoint(const Vector6d& twist)
{
    Matrix6d matrix = Matrix6d::Zero();
    matrix.topLeftCorner<3, 3>() = skew(twist.tail<3>());
    matrix.topRightCorner<3, 3>() = skew(twist.head<3>());
    matrix.bottomRightCorner<3, 3>() = skew(twist.tail<3>());
    return matrix;
}

Matrix6d dexpSe3(const Vector6d& tangent)
{
    Matrix6d matrix = Matrix6d::Zero();
    const Eigen::Vector3d eta = tangent.head<3>();
    const Eigen::Vector3d xi = tangent.tail<3>();
    matrix.topLeftCorner<3, 3>() = dexpSo3(xi);
    matrix.topRightCorner<3, 3>() = cXi(xi, eta);
    matrix.bottomRightCorner<3, 3>() = dexpSo3(xi);
    return matrix;
}

Matrix6d dexpInvSe3(const Vector6d& tangent)
{
    Matrix6d matrix = Matrix6d::Zero();
    const Eigen::Vector3d eta = tangent.head<3>();
    const Eigen::Vector3d xi = tangent.tail<3>();
    matrix.topLeftCorner<3, 3>() = dexpInvSo3(xi);
    matrix.topRightCorner<3, 3>() = dXi(xi, eta);
    matrix.bottomRightCorner<3, 3>() = dexpInvSo3(xi);
    return matrix;
}

Matrix6d dexpDotSe3(const Vector6d& tangent, const Vector6d& tangent_dot)
{
    Matrix6d matrix = Matrix6d::Zero();
    const Eigen::Vector3d eta = tangent.head<3>();
    const Eigen::Vector3d xi = tangent.tail<3>();
    const Eigen::Vector3d eta_dot = tangent_dot.head<3>();
    const Eigen::Vector3d xi_dot = tangent_dot.tail<3>();
    matrix.topLeftCorner<3, 3>() = cXi(xi, xi_dot);
    matrix.topRightCorner<3, 3>() = cDotXi(xi, xi_dot, eta, eta_dot);
    matrix.bottomRightCorner<3, 3>() = cXi(xi, xi_dot);
    return matrix;
}

Vector7d arrayToVector7(const std::array<double, 7>& values)
{
    return Eigen::Map<const Vector7d>(values.data());
}

Matrix7d arrayToMatrix7(const std::array<double, 49>& values)
{
    return Eigen::Map<const Matrix7d>(values.data());
}

Matrix6x7d arrayToMatrix6x7(const std::array<double, 42>& values)
{
    return Eigen::Map<const Matrix6x7d>(values.data());
}

Eigen::Matrix4d arrayToMatrix4(const std::array<double, 16>& values)
{
    return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(values.data());
}

std::array<double, 7> vectorToArray7(const Vector7d& values)
{
    std::array<double, 7> output{};
    for (std::size_t index = 0; index < output.size(); ++index) {
        output[index] = values[static_cast<Eigen::Index>(index)];
    }
    return output;
}

ModelData buildModelData(const franka::RobotState& robot_state,
                         franka_hw::FrankaModelHandle& model_handle)
{
    ModelData data;
    data.q = arrayToVector7(robot_state.q);
    data.dq = arrayToVector7(robot_state.dq);
    data.tau_ext = arrayToVector7(robot_state.tau_ext_hat_filtered);
    data.tau_commanded = arrayToVector7(robot_state.tau_J_d);
    data.mass = arrayToMatrix7(model_handle.getMass());
    data.coriolis = arrayToVector7(model_handle.getCoriolis());
    data.body_jacobian = arrayToMatrix6x7(model_handle.getBodyJacobian(franka::Frame::kEndEffector));
    data.transform = arrayToMatrix4(model_handle.getPose(franka::Frame::kEndEffector));
    data.body_twist = data.body_jacobian * data.dq;
    return data;
}

Vector7d saturateTorqueRate(const Vector7d& desired,
                            const Vector7d& previous,
                            double max_delta_torque)
{
    if (max_delta_torque <= 0.0) {
        return desired;
    }

    Vector7d output = desired;
    for (Eigen::Index index = 0; index < output.size(); ++index) {
        const double delta = desired[index] - previous[index];
        output[index] = previous[index] + std::max(-max_delta_torque, std::min(delta, max_delta_torque));
    }
    return output;
}

Vector7d clampAbs(const Vector7d& values, double limit)
{
    if (limit <= 0.0) {
        return values;
    }

    Vector7d output = values;
    for (Eigen::Index index = 0; index < output.size(); ++index) {
        output[index] = std::max(-limit, std::min(limit, output[index]));
    }
    return output;
}

bool allFinite(const Vector7d& values)
{
    for (Eigen::Index index = 0; index < values.size(); ++index) {
        if (!std::isfinite(values[index])) {
            return false;
        }
    }
    return true;
}

}  // 命名空间 math
}  // 命名空间 space_assembly_control
