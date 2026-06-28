#include "space_assembly_common/tcp_frame.h"

#include "space_assembly_common/transformations.h"

namespace space_assembly_common {
namespace tcp_frame {

namespace transformations = space_assembly_common::transformations;

/**
 * @brief 获取默认 TCP frame 名称。
 * @return 默认 frame_id，当前为 attachment。
 */
std::string defaultTcpFrameId()
{
    return "attachment";
}

/**
 * @brief 构造默认 O_T_EE 到 attachment 的固定变换。
 *
 * 默认值与当前 MuJoCo Panda 模型保持一致：attachment 相对 O_T_EE 沿 z 平移 0.107 m，
 * 并绕 z 轴旋转约 135 deg。
 *
 * @return T_E_T，左侧 {E} 为 Franka O_T_EE，右侧 {T} 为 attachment TCP。
 */
Eigen::Matrix4d defaultTransformEeTcp()
{
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform.block<3, 3>(0, 0) << -0.70710678, -0.70710678, 0.0,
        0.70710678, -0.70710678, 0.0,
        0.0, 0.0, 1.0;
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
bool readTcpFrameParameters(const ros::NodeHandle& node_handle, TcpFrameConfig* config)
{
    if (config == nullptr) {
        return false;
    }

    config->frame_id = defaultTcpFrameId();
    config->transform_ee_tcp = defaultTransformEeTcp();
    node_handle.param<std::string>("tcp_frame_id", config->frame_id, config->frame_id);

    Eigen::Matrix3d rotation = config->transform_ee_tcp.block<3, 3>(0, 0);
    Eigen::Vector3d position = config->transform_ee_tcp.block<3, 1>(0, 3);
    if (!transformations::readMatrix3Param(node_handle, "rotation_ee_tcp", rotation, &rotation) ||
        !transformations::readVector3Param(node_handle, "position_ee_tcp", position, &position)) {
        return false;
    }

    config->transform_ee_tcp.setIdentity();
    config->transform_ee_tcp.block<3, 3>(0, 0) = rotation;
    config->transform_ee_tcp.block<3, 1>(0, 3) = position;
    return true;
}

/**
 * @brief 将 Franka O_T_EE 位姿转换为 TCP 位姿。
 * @param transform_base_ee base/world 到 Franka O_T_EE 的齐次变换 T_O_E。
 * @param transform_ee_tcp Franka O_T_EE 到 TCP 的固定齐次变换 T_E_T。
 * @return base/world 到 TCP 的齐次变换 T_O_T = T_O_E * T_E_T。
 */
Eigen::Matrix4d transformBaseTcp(const Eigen::Matrix4d& transform_base_ee,
                                 const Eigen::Matrix4d& transform_ee_tcp)
{
    return transform_base_ee * transform_ee_tcp;
}

}  // 命名空间 tcp_frame
}  // 命名空间 space_assembly_common
