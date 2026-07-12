#include "space_assembly_common/tcp_frame.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <sstream>
#include <utility>
#include <vector>

#include <ros/node_handle.h>

#include "space_assembly_common/ros_params.h"

namespace space_assembly_common {
namespace tcp_frame {

namespace ros_params = space_assembly_common::ros_params;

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

/**
 * @brief 获取默认 TCP frame 名称。
 * @return 默认 frame_id，当前为 attachment。
 */
std::string defaultTcpFrameId() { return "attachment"; }

/**
 * @brief 构造默认 O_T_EE 到 attachment 的固定变换。
 *
 * 默认值与当前 MuJoCo Panda 模型保持一致：attachment 相对 O_T_EE 沿 z 平移 0.107 m，
 * 并绕 z 轴旋转约 135 deg。
 *
 * @return T_E_T，左侧 {E} 为 Franka O_T_EE，右侧 {T} 为 attachment TCP。
 */
Eigen::Matrix4d defaultTransformEeTcp() {
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) << -0.70710678, -0.70710678, 0.0, 0.70710678, -0.70710678, 0.0, 0.0, 0.0, 1.0;
    transform.block<3, 1>(0, 3) = Eigen::Vector3d(0.0, 0.0, 0.107);
    return transform;
}

/**
 * @brief 从 ROS 参数读取 TCP frame 配置。
 *
 * 读取参数 tcp_frame_id、rotation_ee_tcp 和 position_ee_tcp；如果参数不存在，
 * 使用 defaultTcpFrameId() 和 defaultTransformEeTcp() 的默认 attachment 配置。
 *
 * @param node_handle 参数所在 NodeHandle。
 * @param config 输出 TCP frame 配置。
 * @return 参数读取成功且矩阵/向量长度正确时返回 true。
 */
bool readTcpFrameParameters(const ros::NodeHandle &node_handle, TcpFrameConfig *config) {
    if (config == nullptr) {
        return false;
    }

    TcpFrameConfig candidate;
    candidate.frame_id = defaultTcpFrameId();
    candidate.transform_ee_tcp = defaultTransformEeTcp();
    node_handle.param<std::string>("tcp_frame_id", candidate.frame_id,
                                   candidate.frame_id);

    Eigen::Matrix3d rotation = candidate.transform_ee_tcp.block<3, 3>(0, 0);
    Eigen::Vector3d position = candidate.transform_ee_tcp.block<3, 1>(0, 3);
    if (!ros_params::readMatrix3Param(node_handle, "rotation_ee_tcp", rotation, &rotation) ||
        !ros_params::readVector3Param(node_handle, "position_ee_tcp", position, &position)) {
        return false;
    }

    candidate.transform_ee_tcp.setIdentity();
    candidate.transform_ee_tcp.block<3, 3>(0, 0) = rotation;
    candidate.transform_ee_tcp.block<3, 1>(0, 3) = position;
    *config = std::move(candidate);
    return true;
}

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
