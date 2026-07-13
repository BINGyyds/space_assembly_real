#include "space_assembly_common/geometry.h"

// 李群实现。
#include <algorithm>
#include <array>
#include <cmath>

namespace space_assembly_common {
namespace lie_group {

namespace {

constexpr double kNearZero = 1.0e-6;
constexpr double kSmallAngleSeriesThreshold = 1.0e-3;
constexpr double kClosedFormSeriesThreshold = 1.0e-2;

struct DifferentialCoefficients {
    double beta;
    double gamma_1;
    double gamma_2;
    double gamma_3;
};

DifferentialCoefficients differentialCoefficients(double theta)
{
    const double theta_sq = theta * theta;
    if (theta < kClosedFormSeriesThreshold) {
        const double theta_fourth = theta_sq * theta_sq;
        const double theta_sixth = theta_fourth * theta_sq;
        return {
            1.0 - theta_sq / 12.0 + theta_fourth / 360.0 -
                theta_sixth / 20160.0,
            1.0 / 6.0 - theta_sq / 120.0 + theta_fourth / 5040.0,
            -1.0 / 12.0 + theta_sq / 180.0 - theta_fourth / 6720.0,
            -1.0 / 60.0 + theta_sq / 1260.0 - theta_fourth / 60480.0};
    }

    const double s = 2.0 * std::sin(0.5 * theta) / theta;
    const double alpha = s * std::cos(0.5 * theta);
    const double beta = s * s;
    const double gamma_1 = (1.0 - alpha) / theta_sq;
    return {beta,
            gamma_1,
            (alpha - beta) / theta_sq,
            (0.5 * beta - 3.0 * gamma_1) / theta_sq};
}

struct DifferentialInverseCoefficients {
    double factor;
    double xi_hat_sq_factor;
};

DifferentialInverseCoefficients differentialInverseCoefficients(double theta)
{
    const double theta_sq = theta * theta;
    if (theta < kClosedFormSeriesThreshold) {
        const double theta_fourth = theta_sq * theta_sq;
        return {1.0 / 12.0 + theta_sq / 720.0 + theta_fourth / 30240.0,
                1.0 / 360.0 + theta_sq / 7560.0};
    }

    const double beta = 2.0 * (1.0 - std::cos(theta)) / theta_sq;
    const double half_theta_cotangent = (theta / 2.0) / std::tan(theta / 2.0);
    return {(1.0 - half_theta_cotangent) / theta_sq,
            (1.0 / beta + half_theta_cotangent - 2.0) /
                (theta_sq * theta_sq)};
}

using MatrixPowers = std::array<Matrix6d, 11>;

MatrixPowers powersThroughTen(const Matrix6d& matrix)
{
    MatrixPowers powers;
    powers[0] = Matrix6d::Identity();
    for (std::size_t exponent = 1; exponent < powers.size(); ++exponent) {
        powers[exponent] = powers[exponent - 1] * matrix;
    }
    return powers;
}

Matrix6d dexpSeries(const Matrix6d& adjoint_matrix)
{
    const MatrixPowers powers = powersThroughTen(adjoint_matrix);
    Matrix6d result = Matrix6d::Identity();
    double inverse_factorial = 1.0;
    for (std::size_t exponent = 1; exponent <= 10; ++exponent) {
        inverse_factorial /= static_cast<double>(exponent + 1);
        result += inverse_factorial * powers[exponent];
    }
    return result;
}

Matrix6d dexpInvSeries(const Matrix6d& adjoint_matrix)
{
    const MatrixPowers powers = powersThroughTen(adjoint_matrix);
    return Matrix6d::Identity() - 0.5 * powers[1] + (1.0 / 12.0) * powers[2] -
           (1.0 / 720.0) * powers[4] + (1.0 / 30240.0) * powers[6] -
           (1.0 / 1209600.0) * powers[8] +
           (5.0 / 239500800.0) * powers[10];
}

Matrix6d dexpDotSeries(const Matrix6d& adjoint_matrix,
                       const Matrix6d& adjoint_matrix_dot)
{
    const MatrixPowers powers = powersThroughTen(adjoint_matrix);
    Matrix6d result = Matrix6d::Zero();
    double inverse_factorial = 1.0;
    for (std::size_t exponent = 1; exponent <= 10; ++exponent) {
        inverse_factorial /= static_cast<double>(exponent + 1);
        Matrix6d power_derivative = Matrix6d::Zero();
        for (std::size_t index = 0; index < exponent; ++index) {
            power_derivative += powers[index] * adjoint_matrix_dot *
                                powers[exponent - 1 - index];
        }
        result += inverse_factorial * power_derivative;
    }
    return result;
}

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
    const DifferentialCoefficients coefficients =
        differentialCoefficients(theta);
    const double xi_dot_eta = xi.dot(eta);

    return 0.5 * coefficients.beta * eta_hat +
           coefficients.gamma_1 * eta_xi +
           coefficients.gamma_2 * xi_dot_eta * xi_hat +
           coefficients.gamma_3 * xi_dot_eta * xi_hat_sq;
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
    const DifferentialInverseCoefficients coefficients =
        differentialInverseCoefficients(theta);
    const double xi_dot_eta = xi.dot(eta);

    return -0.5 * eta_hat +
           coefficients.factor * eta_xi +
           coefficients.xi_hat_sq_factor * xi_dot_eta * xi_hat_sq;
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
    const DifferentialCoefficients coefficients =
        differentialCoefficients(theta);
    const double zeta_eta = xi.dot(eta) * xi_dot_xi / theta_sq;
    const double delta_0 = xi_dot.dot(eta) + xi.dot(eta_dot);
    const Eigen::Matrix3d delta_1 =
        xi.dot(eta) * skew(xi_dot) + xi_dot_xi * skew(eta) + (delta_0 - 4.0 * zeta_eta) * xi_hat;
    const Eigen::Matrix3d delta_2 =
        xi.dot(eta) * bracket(xi, xi_dot) + xi_dot_xi * bracket(xi, eta) +
        (delta_0 - 5.0 * zeta_eta) * xi_hat_sq;

    return 0.5 * coefficients.beta *
               (skew(eta_dot) - zeta_eta * xi_hat) +
           coefficients.gamma_1 *
               (bracket(eta_dot, xi) + bracket(eta, xi_dot) +
                zeta_eta * xi_hat) +
           coefficients.gamma_2 * (delta_1 + zeta_eta * xi_hat_sq) +
           coefficients.gamma_3 * delta_2;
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
    const DifferentialCoefficients coefficients =
        differentialCoefficients(theta);
    const Eigen::Matrix3d tangent_hat = skew(tangent);
    const Eigen::Matrix3d tangent_hat_sq = tangent_hat * tangent_hat;
    return Eigen::Matrix3d::Identity() +
           0.5 * coefficients.beta * tangent_hat +
           coefficients.gamma_1 * tangent_hat_sq;
}

/**
 * @brief 旋转指数映射右微分的逆。
 * @param tangent 当前旋转切空间旋转向量。
 * @return 旋转右微分逆矩阵。
 */
Eigen::Matrix3d dexpInvRotation(const Eigen::Vector3d& tangent)
{
    const double theta = tangent.norm();
    const DifferentialInverseCoefficients coefficients =
        differentialInverseCoefficients(theta);
    const Eigen::Matrix3d tangent_hat = skew(tangent);
    const Eigen::Matrix3d tangent_hat_sq = tangent_hat * tangent_hat;
    return Eigen::Matrix3d::Identity() - 0.5 * tangent_hat +
           coefficients.factor * tangent_hat_sq;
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
    const Eigen::Vector3d xi = tangent.tail<3>();
    if (xi.norm() < kSmallAngleSeriesThreshold) {
        return dexpSeries(littleAdjoint(tangent));
    }

    Matrix6d matrix = Matrix6d::Zero();
    const Eigen::Vector3d eta = tangent.head<3>();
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
    const Eigen::Vector3d xi = tangent.tail<3>();
    if (xi.norm() < kSmallAngleSeriesThreshold) {
        return dexpInvSeries(littleAdjoint(tangent));
    }

    Matrix6d matrix = Matrix6d::Zero();
    const Eigen::Vector3d eta = tangent.head<3>();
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
    const Eigen::Vector3d xi = tangent.tail<3>();
    if (xi.norm() < kSmallAngleSeriesThreshold) {
        return dexpDotSeries(littleAdjoint(tangent),
                             littleAdjoint(tangent_dot));
    }

    Matrix6d matrix = Matrix6d::Zero();
    const Eigen::Vector3d eta = tangent.head<3>();
    const Eigen::Vector3d eta_dot = tangent_dot.head<3>();
    const Eigen::Vector3d xi_dot = tangent_dot.tail<3>();
    matrix.topLeftCorner<3, 3>() = cXi(xi, xi_dot);
    matrix.topRightCorner<3, 3>() = cDotXi(xi, xi_dot, eta, eta_dot);
    matrix.bottomRightCorner<3, 3>() = cXi(xi, xi_dot);
    return matrix;
}

}  // 命名空间 lie_group
}  // 命名空间 space_assembly_common

// 通用数学实现。
#include <algorithm>
#include <cmath>

namespace space_assembly_common {
namespace math_utils {

double normalizeAngle(double angle) {
  constexpr double kPi = 3.14159265358979323846;
  constexpr double kTwoPi = 2.0 * kPi;
  double normalized = std::fmod(angle + kPi, kTwoPi);
  if (normalized < 0.0) {
    normalized += kTwoPi;
  }
  return normalized - kPi;
}

lie_group::Vector6d taskVector(double translation, double rotation) {
  lie_group::Vector6d output = lie_group::Vector6d::Zero();
  output << translation, translation, translation, rotation, rotation, rotation;
  return output;
}

lie_group::Matrix6d diagonalMatrix(const lie_group::Vector6d &diagonal) {
  return diagonal.asDiagonal();
}

lie_group::Vector6d clampAbs(const lie_group::Vector6d &values,
                             const lie_group::Vector6d &limits) {
  lie_group::Vector6d output = values;
  for (Eigen::Index index = 0; index < output.size(); ++index) {
    const double limit = limits[index];
    if (std::isfinite(limit) && limit > 0.0) {
      output[index] = std::max(-limit, std::min(limit, output[index]));
    }
  }
  return output;
}

bool clampAbsFinite(const lie_group::Vector6d &values,
                    const lie_group::Vector6d &limits,
                    lie_group::Vector6d *output) {
  if (output == nullptr) {
    return false;
  }
  for (Eigen::Index index = 0; index < values.size(); ++index) {
    if (!std::isfinite(values[index]) || !std::isfinite(limits[index]) ||
        limits[index] < 0.0) {
      return false;
    }
  }

  lie_group::Vector6d limited = values;
  for (Eigen::Index index = 0; index < limited.size(); ++index) {
    limited[index] =
        std::max(-limits[index], std::min(limits[index], values[index]));
  }
  *output = limited;
  return true;
}

std::vector<double> vectorToStd(const Eigen::Vector3d &value) {
  return {value.x(), value.y(), value.z()};
}

} // namespace math_utils
} // namespace space_assembly_common

// TCP 坐标系实现。
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <sstream>
#include <utility>
#include <vector>

#include <ros/node_handle.h>


namespace space_assembly_common {
namespace tcp_frame {

namespace {

using XmlValue = XmlRpc::XmlRpcValue;

constexpr double kSo3Tolerance = 1.0e-6;

bool fail(std::string *detail, const std::string &message) {
    if (detail != nullptr) {
        *detail = message;
    }
    return false;
}

bool hasOnlyKeys(const XmlValue &value,
                 const std::initializer_list<const char *> allowed,
                 std::string *detail) {
    for (auto iterator = value.begin(); iterator != value.end(); ++iterator) {
        const bool recognized =
            std::any_of(allowed.begin(), allowed.end(), [&](const char *key) {
                return iterator->first == key;
            });
        if (!recognized) {
            return fail(detail, "tcp." + iterator->first + ": unknown key");
        }
    }
    return true;
}

bool requireMember(const XmlValue &value, const std::string &key,
                   std::string *detail) {
    if (!value.hasMember(key)) {
        return fail(detail, "tcp." + key + ": missing required key");
    }
    return true;
}

bool parseNumber(const XmlValue &value, const std::string &path,
                 double *output, std::string *detail) {
    double candidate = 0.0;
    if (value.getType() == XmlValue::TypeInt) {
        candidate = static_cast<int>(value);
    } else if (value.getType() == XmlValue::TypeDouble) {
        candidate = static_cast<double>(value);
    } else {
        return fail(detail, path + ": expected int or double");
    }
    if (!std::isfinite(candidate)) {
        return fail(detail, path + ": value must be finite");
    }
    *output = candidate;
    return true;
}

bool parseNumberArray(const XmlValue &value, const int expected_size,
                      const std::string &path, std::vector<double> *output,
                      std::string *detail) {
    if (value.getType() != XmlValue::TypeArray) {
        return fail(detail, path + ": expected numeric array");
    }
    if (value.size() != expected_size) {
        std::ostringstream message;
        message << path << ": expected array length " << expected_size;
        return fail(detail, message.str());
    }

    std::vector<double> candidate(static_cast<std::size_t>(expected_size));
    for (int index = 0; index < expected_size; ++index) {
        std::ostringstream element_path;
        element_path << path << '[' << index << ']';
        if (!parseNumber(value[index], element_path.str(),
                         &candidate[static_cast<std::size_t>(index)], detail)) {
            return false;
        }
    }
    *output = std::move(candidate);
    return true;
}

bool validateRotation(const Eigen::Matrix3d &rotation, std::string *detail) {
    const double orthogonality_error =
        (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm();
    if (!std::isfinite(orthogonality_error) ||
        !(orthogonality_error < kSo3Tolerance)) {
        return fail(detail,
                    "tcp.rotation_ee_tcp: orthogonality error must be < 1e-6");
    }

    const double determinant_error = std::abs(rotation.determinant() - 1.0);
    if (!std::isfinite(determinant_error) ||
        !(determinant_error < kSo3Tolerance)) {
        return fail(detail,
                    "tcp.rotation_ee_tcp: determinant error must be < 1e-6");
    }
    return true;
}

}  // namespace

bool parseRequiredTcpFrameParameters(const XmlRpc::XmlRpcValue &value,
                                     TcpFrameConfig *config,
                                     std::string *detail) {
    if (config == nullptr) {
        return fail(detail, "tcp output: config pointer is null");
    }
    if (value.getType() != XmlValue::TypeStruct) {
        return fail(detail, "tcp: expected struct");
    }
    if (!hasOnlyKeys(value,
                     {"tcp_frame_id", "rotation_ee_tcp", "position_ee_tcp"},
                     detail)) {
        return false;
    }
    for (const char *key :
         {"tcp_frame_id", "rotation_ee_tcp", "position_ee_tcp"}) {
        if (!requireMember(value, key, detail)) {
            return false;
        }
    }

    const XmlValue &frame_value = value["tcp_frame_id"];
    if (frame_value.getType() != XmlValue::TypeString) {
        return fail(detail, "tcp.tcp_frame_id: expected non-empty string");
    }
    const std::string frame_id = static_cast<std::string>(frame_value);
    if (frame_id.empty()) {
        return fail(detail, "tcp.tcp_frame_id: value must be non-empty");
    }
    if (frame_id.front() == '/') {
        return fail(detail,
                    "tcp.tcp_frame_id: TF frame must not start with '/'");
    }

    std::vector<double> rotation_values;
    std::vector<double> position_values;
    if (!parseNumberArray(value["rotation_ee_tcp"], 9,
                          "tcp.rotation_ee_tcp", &rotation_values, detail) ||
        !parseNumberArray(value["position_ee_tcp"], 3,
                          "tcp.position_ee_tcp", &position_values, detail)) {
        return false;
    }

    Eigen::Matrix3d rotation;
    for (Eigen::Index row = 0; row < 3; ++row) {
        for (Eigen::Index column = 0; column < 3; ++column) {
            const auto index = static_cast<std::size_t>(row * 3 + column);
            rotation(row, column) = rotation_values[index];
        }
    }
    if (!validateRotation(rotation, detail)) {
        return false;
    }

    TcpFrameConfig candidate;
    candidate.frame_id = frame_id;
    candidate.transform_ee_tcp.setIdentity();
    candidate.transform_ee_tcp.block<3, 3>(0, 0) = rotation;
    candidate.transform_ee_tcp.block<3, 1>(0, 3) =
        Eigen::Vector3d(position_values[0], position_values[1],
                        position_values[2]);
    *config = std::move(candidate);
    if (detail != nullptr) {
        detail->clear();
    }
    return true;
}

bool readRequiredTcpFrameParameters(const ros::NodeHandle &node_handle,
                                    TcpFrameConfig *config,
                                    std::string *detail) {
    const std::string context =
        "TCP namespace '" + node_handle.getNamespace() + "': ";
    if (config == nullptr) {
        return fail(detail, context + "output config pointer is null");
    }

    XmlValue value;
    if (!node_handle.getParam("", value)) {
        return fail(detail, context + "namespace root is missing");
    }

    TcpFrameConfig candidate;
    std::string parse_detail;
    if (!parseRequiredTcpFrameParameters(value, &candidate, &parse_detail)) {
        return fail(detail, context + parse_detail);
    }
    *config = std::move(candidate);
    if (detail != nullptr) {
        detail->clear();
    }
    return true;
}

/**
 * @brief 将 Franka O_T_EE 位姿转换为 TCP 位姿。
 * @param transform_base_ee base/world 到 Franka O_T_EE 的齐次变换 T_O_E。
 * @param transform_ee_tcp Franka O_T_EE 到 TCP 的固定齐次变换 T_E_T。
 * @return base/world 到 TCP 的齐次变换 T_O_T = T_O_E * T_E_T。
 */
Eigen::Matrix4d transformBaseTcp(const Eigen::Matrix4d &transform_base_ee, const Eigen::Matrix4d &transform_ee_tcp) {
    return transform_base_ee * transform_ee_tcp;
}

} // namespace tcp_frame
} // namespace space_assembly_common

// ROS 几何转换实现。
#include <algorithm>
#include <cmath>

namespace space_assembly_common {
namespace transformations {

/**
 * @brief 将 FrankaState::O_T_EE 数组转换为 Eigen 齐次变换矩阵。
 * @param values Franka state 中按列主序存储的 4x4 末端位姿数组。
 * @return Eigen 4x4 齐次变换矩阵，表示 O_T_EE。
 */
Eigen::Matrix4d
transformFromFrankaArray(const franka_msgs::FrankaState::_O_T_EE_type &values) {
  return Eigen::Map<const Eigen::Matrix<double, 4, 4, Eigen::ColMajor>>(
      values.data());
}

/**
 * @brief 将 Eigen 齐次变换转换为 ROS Pose。
 * @param transform Eigen 4x4 齐次变换矩阵。
 * @return ROS Pose，位置来自矩阵平移项，姿态四元数已归一化并统一到 w >= 0。
 */
geometry_msgs::Pose poseFromTransform(const Eigen::Matrix4d &transform) {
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
Eigen::Matrix4d transformFromPose(const geometry_msgs::Pose &pose) {
  Eigen::Quaterniond quaternion(pose.orientation.w, pose.orientation.x,
                                pose.orientation.y, pose.orientation.z);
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
 * @return 顺序为 [linear_x, linear_y, linear_z, angular_x, angular_y,
 * angular_z] 的向量。
 */
lie_group::Vector6d vectorFromTwist(const geometry_msgs::Twist &twist) {
  lie_group::Vector6d output = lie_group::Vector6d::Zero();
  output << twist.linear.x, twist.linear.y, twist.linear.z, twist.angular.x,
      twist.angular.y, twist.angular.z;
  return output;
}

/**
 * @brief 将 ROS Accel 转换为内部 6 维向量。
 * @param acceleration ROS Accel 消息字段。
 * @return 顺序为 [linear_x, linear_y, linear_z, angular_x, angular_y,
 * angular_z] 的向量。
 */
lie_group::Vector6d vectorFromAccel(const geometry_msgs::Accel &acceleration) {
  lie_group::Vector6d output = lie_group::Vector6d::Zero();
  output << acceleration.linear.x, acceleration.linear.y, acceleration.linear.z,
      acceleration.angular.x, acceleration.angular.y, acceleration.angular.z;
  return output;
}

/**
 * @brief 将 ROS Wrench 转换为内部 6 维向量。
 * @param wrench ROS Wrench 消息字段。
 * @return 顺序为 [force_x, force_y, force_z, torque_x, torque_y, torque_z]
 * 的向量。
 */
lie_group::Vector6d vectorFromWrench(const geometry_msgs::Wrench &wrench) {
  lie_group::Vector6d output = lie_group::Vector6d::Zero();
  output << wrench.force.x, wrench.force.y, wrench.force.z, wrench.torque.x,
      wrench.torque.y, wrench.torque.z;
  return output;
}

/**
 * @brief 从 WrenchStamped 中读取三维力。
 * @param message 原始六维力消息。
 * @return message.header.frame_id 对应坐标系下的三维力。
 */
Eigen::Vector3d
forceFromWrenchStamped(const geometry_msgs::WrenchStamped &message) {
  return Eigen::Vector3d(message.wrench.force.x, message.wrench.force.y,
                         message.wrench.force.z);
}

/**
 * @brief 从 WrenchStamped 中读取三维力矩。
 * @param message 原始六维力消息。
 * @return message.header.frame_id 对应坐标系下的三维力矩。
 */
Eigen::Vector3d
torqueFromWrenchStamped(const geometry_msgs::WrenchStamped &message) {
  return Eigen::Vector3d(message.wrench.torque.x, message.wrench.torque.y,
                         message.wrench.torque.z);
}

Eigen::Matrix4d interpolateTransform(const Eigen::Matrix4d &start,
                                     const Eigen::Matrix4d &end, double alpha) {
  const double clipped_alpha = std::max(0.0, std::min(1.0, alpha));

  Eigen::Quaterniond q_start(start.block<3, 3>(0, 0));
  Eigen::Quaterniond q_end(end.block<3, 3>(0, 0));
  if (q_start.norm() < 1.0e-9) {
    q_start = Eigen::Quaterniond::Identity();
  } else {
    q_start.normalize();
  }
  if (q_end.norm() < 1.0e-9) {
    q_end = Eigen::Quaterniond::Identity();
  } else {
    q_end.normalize();
  }
  if (q_start.dot(q_end) < 0.0) {
    q_end.coeffs() *= -1.0;
  }

  Eigen::Matrix4d output = Eigen::Matrix4d::Identity();
  output.block<3, 3>(0, 0) =
      q_start.slerp(clipped_alpha, q_end).toRotationMatrix();
  output.block<3, 1>(0, 3) = (1.0 - clipped_alpha) * start.block<3, 1>(0, 3) +
                             clipped_alpha * end.block<3, 1>(0, 3);
  return output;
}

Eigen::Vector3d rollPitchYawZyx(const Eigen::Matrix3d &rotation) {
  const double sin_pitch = std::max(-1.0, std::min(1.0, -rotation(2, 0)));
  const double pitch = std::asin(sin_pitch);
  const double cos_pitch = std::cos(pitch);

  double roll = 0.0;
  double yaw = 0.0;
  if (std::abs(cos_pitch) > 1.0e-9) {
    roll = std::atan2(rotation(2, 1), rotation(2, 2));
    yaw = std::atan2(rotation(1, 0), rotation(0, 0));
  } else {
    roll = std::atan2(-rotation(1, 2), rotation(1, 1));
  }
  return Eigen::Vector3d(roll, pitch, yaw);
}

lie_group::Vector6d
bodyGeometricTwistFromWorld(const Eigen::Matrix4d &transform_world_body,
                            const lie_group::Vector6d &world_twist) {
  const Eigen::Matrix3d rotation = transform_world_body.block<3, 3>(0, 0);
  lie_group::Vector6d body_twist;
  body_twist.head<3>() = rotation.transpose() * world_twist.head<3>();
  body_twist.tail<3>() = rotation.transpose() * world_twist.tail<3>();
  return body_twist;
}

lie_group::Vector6d
worldGeometricTwistFromBody(const Eigen::Matrix4d &transform_world_body,
                            const lie_group::Vector6d &body_twist) {
  const Eigen::Matrix3d rotation = transform_world_body.block<3, 3>(0, 0);
  lie_group::Vector6d world_twist;
  world_twist.head<3>() = rotation * body_twist.head<3>();
  world_twist.tail<3>() = rotation * body_twist.tail<3>();
  return world_twist;
}

lie_group::Vector6d worldGeometricAccelerationFromBody(
    const Eigen::Matrix4d &transform_world_body,
    const lie_group::Vector6d &body_twist,
    const lie_group::Vector6d &body_acceleration) {
  const Eigen::Matrix3d rotation = transform_world_body.block<3, 3>(0, 0);
  lie_group::Vector6d world_acceleration;
  world_acceleration.head<3>() =
      rotation * (body_acceleration.head<3>() +
                  body_twist.tail<3>().cross(body_twist.head<3>()));
  world_acceleration.tail<3>() = rotation * body_acceleration.tail<3>();
  return world_acceleration;
}

} // namespace transformations
} // namespace space_assembly_common
