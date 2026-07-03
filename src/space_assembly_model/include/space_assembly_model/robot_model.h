#pragma once

#include <array>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pinocchio/multibody/fwd.hpp>
#include <franka_msgs/FrankaState.h>

namespace space_assembly_model {

using Vector7d = Eigen::Matrix<double, 7, 1>;

/**
 * @brief 固定基 Franka 模型配置。
 */
struct RobotModelConfig {
    std::string urdf_xml;
    std::string arm_id = "panda";
    std::vector<std::string> joint_names = {
        "panda_joint1", "panda_joint2", "panda_joint3", "panda_joint4",
        "panda_joint5", "panda_joint6", "panda_joint7",
    };
    std::string base_frame = "panda_link0";
    std::string end_effector_frame = "panda_link7";
};

/**
 * @brief 阻尼最小二乘 IK 参数。
 */
struct InverseKinematicsOptions {
    int max_iterations = 100;
    double tolerance = 1.0e-6;
    double damping = 1.0e-8;
    double step_size = 1.0;
};

/**
 * @brief 机器人模型正/逆运动学工具。
 *
 * 当前实现只面向固定基 Panda 7 轴机械臂。默认输入/输出的 7 维关节向量顺序为
 * franka_description URDF 中的 panda_joint1 到 panda_joint7。末端目标位姿表达在 base_frame 中。
 */
class RobotModel {
public:
    /**
     * @brief 从模型配置构造机器人模型。
     * @param config 模型配置。默认使用 franka_description 生成的 URDF XML。
     */
    explicit RobotModel(const RobotModelConfig &config);

    /**
     * @brief 从 URDF XML 字符串、关节前缀和 frame 名称构造机器人模型。
     * @param urdf_xml URDF XML 字符串。
     * @param arm_id Franka arm 前缀，通常为 panda。
     * @param base_frame 固定基座 frame，URDF 模型通常为 panda_link0。
     * @param end_effector_frame IK/FK 使用的末端 frame，无手爪 URDF 模型通常为 panda_link7。
     */
    RobotModel(const std::string &urdf_xml, const std::string &arm_id, const std::string &base_frame,
               const std::string &end_effector_frame);

    /**
     * @brief 析构机器人模型资源。
     */
    ~RobotModel();

    /**
     * @brief 将 FrankaState 中的 q 提取为内部 7 维关节向量。
     * @param state Franka state 消息。
     * @return 顺序与 RobotModelConfig::joint_names 一致的 7 维关节角。
     */
    static Vector7d jointPositionFromFrankaState(const franka_msgs::FrankaState &state);

    /**
     * @brief 计算末端 frame 相对 base frame 的正运动学。
     * @param joint_position 7 维关节角。
     * @return base 到 end_effector_frame 的齐次变换。
     */
    Eigen::Matrix4d forwardKinematics(const Vector7d &joint_position) const;

    /**
     * @brief 对给定位姿执行阻尼最小二乘 IK。
     * @param target_transform 目标末端位姿，表达在 base_frame 中。
     * @param seed 初始关节角。
     * @param options IK 迭代参数。
     * @param solution 输出关节角。
     * @param final_error_norm 可选输出最终 6 维误差范数。
     * @return 收敛到 tolerance 内返回 true，否则返回 false。
     */
    bool inverseKinematics(const Eigen::Matrix4d &target_transform, const Vector7d &seed,
                           const InverseKinematicsOptions &options, Vector7d *solution,
                           double *final_error_norm = nullptr) const;

    /**
     * @brief 获取模型末端 frame 名称。
     * @return 末端 frame 名称。
     */
    const std::string &endEffectorFrame() const;

private:
    struct JointMap {
        std::array<int, 7> q_index{};
        std::array<int, 7> v_index{};
    };

    Eigen::VectorXd buildFullConfiguration(const Vector7d &joint_position) const;
    JointMap buildJointMap(const std::vector<std::string> &joint_names) const;
    Eigen::Matrix4d frameTransformInBase(const Eigen::VectorXd &full_configuration) const;
    Eigen::Matrix<double, 6, 7> frameJacobianInLocal(const Eigen::VectorXd &full_configuration) const;

    std::string arm_id_;
    std::string base_frame_;
    std::string end_effector_frame_;
    std::unique_ptr<pinocchio::Model> model_;
    mutable std::unique_ptr<pinocchio::Data> data_;
    JointMap joint_map_;
    long base_frame_id_ = -1;
    long end_effector_frame_id_ = -1;
};

} // namespace space_assembly_model
