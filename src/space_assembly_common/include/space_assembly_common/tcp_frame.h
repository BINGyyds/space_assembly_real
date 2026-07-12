#pragma once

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
 * 实际任务 TCP 为 {T}=attachment。transform_ee_tcp 表示 T_E_T。
 */
struct TcpFrameConfig
{
    std::string frame_id = "attachment";
    Eigen::Matrix4d transform_ee_tcp = Eigen::Matrix4d::Identity();
};

/**
 * @brief 默认 TCP frame 名称。
 * @return 默认 TCP frame_id。
 */
std::string defaultTcpFrameId();

/**
 * @brief 默认 T_E_T 变换。
 *
 * 默认值来自当前 MuJoCo Panda 模型：attachment 相对 O_T_EE 沿 z 平移 0.107 m，
 * 并绕 z 轴旋转约 135 度。
 *
 * @return 默认 O_T_EE 到 attachment 的齐次变换。
 */
Eigen::Matrix4d defaultTransformEeTcp();

/**
 * @brief 从 ROS 参数读取 TCP frame 配置。
 *
 * 参数名为 tcp_frame_id、rotation_ee_tcp、position_ee_tcp；不存在时使用默认 attachment。
 *
 * @param node_handle 参数所在 NodeHandle。
 * @param config 输出 TCP frame 配置。
 * @return 参数长度正确时返回 true。
 */
[[deprecated("legacy default-valued reader; canonical code must use the "
             "required TCP/profile reader")]]
bool readTcpFrameParameters(const ros::NodeHandle& node_handle,
                            TcpFrameConfig* config);

/**
 * @brief Strictly parse the canonical tcp map without defaults.
 *
 * Requires exactly tcp_frame_id, rotation_ee_tcp and position_ee_tcp. Numeric
 * entries must be finite and the rotation must satisfy the repository SO(3)
 * tolerances. The output is unchanged on failure.
 */
bool parseRequiredTcpFrameParameters(const XmlRpc::XmlRpcValue& value,
                                     TcpFrameConfig* config,
                                     std::string* detail);

/**
 * @brief Read and strictly parse a canonical TCP namespace root once.
 *
 * The output is unchanged on missing or invalid parameters.
 */
bool readRequiredTcpFrameParameters(const ros::NodeHandle& node_handle,
                                    TcpFrameConfig* config,
                                    std::string* detail);

/**
 * @brief 将 O_T_EE 转换为 O_T_TCP。
 * @param transform_base_ee Franka base/world 到 O_T_EE 的齐次变换。
 * @param transform_ee_tcp O_T_EE 到 TCP 的固定齐次变换。
 * @return Franka base/world 到 TCP 的齐次变换。
 */
Eigen::Matrix4d transformBaseTcp(const Eigen::Matrix4d& transform_base_ee,
                                 const Eigen::Matrix4d& transform_ee_tcp);

}  // 命名空间 tcp_frame
}  // 命名空间 space_assembly_common
