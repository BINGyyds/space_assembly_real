#pragma once

#include <string>
#include <vector>

#include <Eigen/Core>
#include <yaml-cpp/yaml.h>

#include <space_assembly_msgs/PlannerCommand.h>
#include <space_assembly_msgs/ReferenceTrajectory.h>

namespace space_assembly_planner {

/**
 * @brief 笛卡尔轨迹生成器的固定配置。
 *
 * 该配置来自 planner.yaml，由 ROS 节点在启动时读取。Builder 只负责根据这些配置
 * 和 PlannerCommand 生成 ReferenceTrajectory，不订阅 topic，也不连接 Franka。
 */
struct CartesianTrajectoryBuilderConfig {
    std::string base_frame_id = "panda_link0";
    std::string tcp_frame_id = "attachment";
    std::string preferred_controller = "imp";
    std::string backend = "decoupled";
    double trajectory_dt = 0.001;
    double hold_command_duration = 0.25;
    bool hold_last_point = true;
    bool prepend_current_pose_to_target_commands = true;
    double max_translation_delta = 0.0;
    double max_rotation_delta = 0.0;
    std::vector<double> default_segment_durations{10.0};
};

/**
 * @brief 单次规划请求。
 *
 * start_transform 是收到命令时的当前 attachment/TCP 位姿。command 和 options_yaml
 * 决定生成 hold、单点笛卡尔、多点笛卡尔、圆轨迹或螺旋探索轨迹。
 */
struct CartesianTrajectoryRequest {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    space_assembly_msgs::PlannerCommand command;
    YAML::Node options;
    Eigen::Matrix4d start_transform = Eigen::Matrix4d::Identity();
};

/**
 * @brief 生成单点笛卡尔、多点笛卡尔、圆轨迹和螺旋探索轨迹的统一入口。
 */
class CartesianTrajectoryBuilder {
public:
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    explicit CartesianTrajectoryBuilder(CartesianTrajectoryBuilderConfig config);

    /**
     * @brief 根据请求生成 ReferenceTrajectory。
     * @param request 当前规划命令、options_yaml 和起点位姿。
     * @return 可直接发布给 controller 的 ReferenceTrajectory。
     */
    space_assembly_msgs::ReferenceTrajectory build(const CartesianTrajectoryRequest& request) const;

private:
    CartesianTrajectoryBuilderConfig config_;
};

} // namespace space_assembly_planner
