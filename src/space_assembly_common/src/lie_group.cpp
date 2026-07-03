#include "space_assembly_common/lie_group.h"

#include <algorithm>
#include <cmath>

namespace space_assembly_common {
namespace lie_group {

namespace {

constexpr double kNearZero = 1.0e-6;

/**
 * @brief 判断标量是否接近零。
 * @param value 输入标量。
 * @return 绝对值小于李群公式近零阈值时返回 true。
 */
bool nearZero(double value)
{
    return std::abs(value) < kNearZero;
}

/**
 * @brief 计算 dexp 相关项中反复出现的对称组合。
 * @param a 第一个三维向量。
 * @param b 第二个三维向量。
 * @return skew(a) * skew(b) + skew(b) * skew(a)。
 */
Eigen::Matrix3d bracket(const Eigen::Vector3d& a, const Eigen::Vector3d& b)
{
    return skew(a) * skew(b) + skew(b) * skew(a);
}

/**
 * @brief 计算刚体位姿右微分 dexp 的平移-旋转耦合块。
 * @param xi 旋转切向量。
 * @param eta 平移切向量。
 * @return dexpTransform 的右上角 3x3 耦合块。
 */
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

/**
 * @brief 计算刚体位姿右微分逆 dexp_inv 的平移-旋转耦合块。
 * @param xi 旋转切向量。
 * @param eta 平移切向量。
 * @return dexpInvTransform 的右上角 3x3 耦合块。
 */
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

/**
 * @brief 计算 cXi 对时间的导数。
 * @param xi 当前旋转切向量。
 * @param xi_dot 旋转切向量时间导数。
 * @param eta 当前平移切向量。
 * @param eta_dot 平移切向量时间导数。
 * @return dexp_dot 的右上角 3x3 耦合块。
 */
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

/**
 * @brief 计算三维向量的反对称矩阵。
 * @param vector 输入三维向量。
 * @return 满足 skew(a) * b = a x b 的 3x3 矩阵。
 */
Eigen::Matrix3d skew(const Eigen::Vector3d& vector)
{
    Eigen::Matrix3d matrix;
    matrix << 0.0, -vector.z(), vector.y(),
        vector.z(), 0.0, -vector.x(),
        -vector.y(), vector.x(), 0.0;
    return matrix;
}

/**
 * @brief 旋转指数映射。
 * @param tangent 旋转向量，方向为旋转轴，模长为旋转角。
 * @return tangent 对应的旋转矩阵。
 */
Eigen::Matrix3d expRotation(const Eigen::Vector3d& tangent)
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

/**
 * @brief 旋转对数映射。
 * @param rotation 输入旋转矩阵。
 * @return 对应的旋转向量，方向为旋转轴，模长为旋转角。
 */
Eigen::Vector3d logRotation(const Eigen::Matrix3d& rotation)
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

/**
 * @brief 旋转指数映射的右微分。
 * @param tangent 当前旋转切空间旋转向量。
 * @return 旋转右微分矩阵，用于把切空间速度映射到局部扰动。
 */
Eigen::Matrix3d dexpRotation(const Eigen::Vector3d& tangent)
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

/**
 * @brief 旋转指数映射右微分的逆。
 * @param tangent 当前旋转切空间旋转向量。
 * @return 旋转右微分逆矩阵。
 */
Eigen::Matrix3d dexpInvRotation(const Eigen::Vector3d& tangent)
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

/**
 * @brief 刚体位姿对数映射。
 * @param transform 输入齐次变换矩阵。
 * @return 6 维切向量，顺序为 [translation_error, rotation_error]。
 */
Vector6d logTransform(const Eigen::Matrix4d& transform)
{
    Vector6d tangent = Vector6d::Zero();
    const Eigen::Vector3d xi = logRotation(transform.block<3, 3>(0, 0));
    const Eigen::Vector3d translation = transform.block<3, 1>(0, 3);
    tangent.head<3>() = nearZero(xi.norm()) ? translation : dexpInvRotation(xi) * translation;
    tangent.tail<3>() = xi;
    return tangent;
}

/**
 * @brief 刚体位姿指数映射。
 * @param tangent 6 维切向量，顺序为 [translation, rotation]。
 * @return tangent 对应的齐次变换矩阵。
 */
Eigen::Matrix4d expTransform(const Vector6d& tangent)
{
    const Eigen::Vector3d eta = tangent.head<3>();
    const Eigen::Vector3d xi = tangent.tail<3>();

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) = expRotation(xi);
    transform.block<3, 1>(0, 3) = dexpRotation(xi) * eta;
    return transform;
}

/**
 * @brief 计算刚体位姿伴随矩阵。
 * @param transform 齐次变换矩阵。
 * @return 用于变换 [linear, angular] 顺序 twist 的 6x6 伴随矩阵。
 */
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

/**
 * @brief 计算李代数小伴随矩阵。
 * @param twist 6 维 twist，顺序为 [linear, angular]。
 * @return twist 的 Lie bracket 线性表示矩阵。
 */
Matrix6d littleAdjoint(const Vector6d& twist)
{
    Matrix6d matrix = Matrix6d::Zero();
    matrix.topLeftCorner<3, 3>() = skew(twist.tail<3>());
    matrix.topRightCorner<3, 3>() = skew(twist.head<3>());
    matrix.bottomRightCorner<3, 3>() = skew(twist.tail<3>());
    return matrix;
}

/**
 * @brief 刚体位姿指数映射的右微分。
 * @param tangent 6 维 刚体位姿切向量，顺序为 [translation, rotation]。
 * @return 刚体位姿右微分矩阵。
 */
Matrix6d dexpTransform(const Vector6d& tangent)
{
    Matrix6d matrix = Matrix6d::Zero();
    const Eigen::Vector3d eta = tangent.head<3>();
    const Eigen::Vector3d xi = tangent.tail<3>();
    matrix.topLeftCorner<3, 3>() = dexpRotation(xi);
    matrix.topRightCorner<3, 3>() = cXi(xi, eta);
    matrix.bottomRightCorner<3, 3>() = dexpRotation(xi);
    return matrix;
}

/**
 * @brief 刚体位姿指数映射右微分的逆。
 * @param tangent 6 维 刚体位姿切向量，顺序为 [translation, rotation]。
 * @return 刚体位姿右微分逆矩阵。
 */
Matrix6d dexpInvTransform(const Vector6d& tangent)
{
    Matrix6d matrix = Matrix6d::Zero();
    const Eigen::Vector3d eta = tangent.head<3>();
    const Eigen::Vector3d xi = tangent.tail<3>();
    matrix.topLeftCorner<3, 3>() = dexpInvRotation(xi);
    matrix.topRightCorner<3, 3>() = dXi(xi, eta);
    matrix.bottomRightCorner<3, 3>() = dexpInvRotation(xi);
    return matrix;
}

/**
 * @brief 刚体位姿右微分对时间的导数。
 * @param tangent 当前 6 维 刚体位姿切向量。
 * @param tangent_dot tangent 的时间导数。
 * @return 刚体位姿右微分导数矩阵。
 */
Matrix6d dexpDotTransform(const Vector6d& tangent, const Vector6d& tangent_dot)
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

}  // 命名空间 lie_group
}  // 命名空间 space_assembly_common
