#include <pinocchio/fwd.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <XmlRpcValue.h>
#include <franka_msgs/FrankaState.h>
#include <geometry_msgs/WrenchStamped.h>
#include <ros/ros.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/tcp_frame.h>
#include <space_assembly_common/transformations.h>
#include <space_assembly_model/robot_model.h>
#include <trajectory_msgs/JointTrajectory.h>

#include "space_assembly_sensor/ft_sensor_calibration.h"

namespace {

namespace lie_group = space_assembly_common::lie_group;
namespace tcp_frame = space_assembly_common::tcp_frame;
namespace transformations = space_assembly_common::transformations;

using space_assembly_model::InverseKinematicsOptions;
using space_assembly_model::RobotModel;
using space_assembly_model::RobotModelConfig;
using space_assembly_model::Vector7d;
using space_assembly_sensor::FtSensorStaticSample;

/**
 * @brief 自动采样节点运行配置。
 */
struct AutoSamplerConfig
{
    std::string raw_wrench_topic = "/space_assembly/ft_sensor/raw";
    std::string state_topic = "/franka_state_controller/franka_states";
    std::string trajectory_command_topic = "/position_joint_trajectory_controller/command";
    std::string urdf_param = "/pinocchio_robot_description";
    std::string arm_id = "panda";
    std::string base_frame = "panda_link0";
    std::string end_effector_frame = "panda_link7";
    std::vector<std::string> joint_names = {
        "panda_joint1", "panda_joint2", "panda_joint3", "panda_joint4",
        "panda_joint5", "panda_joint6", "panda_joint7",
    };
    tcp_frame::TcpFrameConfig tcp_config;
    InverseKinematicsOptions ik_options;
    double command_start_delay = 0.2;
    double move_duration = 4.0;
    double goal_wait_timeout = 12.0;
    double joint_goal_tolerance = 0.03;
    double settle_time = 1.0;
    int sample_count = 100;
    double sample_rate = 100.0;
    double sample_wait_timeout = 30.0;
    std::string samples_csv_path = "/tmp/space_assembly_ft_sensor_samples.csv";
    bool overwrite_samples = true;
    std::vector<lie_group::Vector6d> relative_delta_body_list;
};

/**
 * @brief 保存自动采样期间最新的 raw wrench 和 Franka state。
 */
class LatestMessages
{
public:
    /**
     * @brief 缓存最新 raw wrench。
     * @param message 传感器原始六维力消息。
     */
    void wrenchCallback(const geometry_msgs::WrenchStampedConstPtr& message)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_wrench_ = *message;
        ++wrench_sequence_;
    }

    /**
     * @brief 缓存最新 Franka state。
     * @param message Franka 状态消息。
     */
    void stateCallback(const franka_msgs::FrankaStateConstPtr& message)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_state_ = *message;
        ++state_sequence_;
    }

    /**
     * @brief 读取最近一帧 Franka state。
     * @param state 输出 Franka state。
     * @return 已经收到过 state 时返回 true。
     */
    bool latestState(franka_msgs::FrankaState* state) const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_sequence_ == 0) {
            return false;
        }
        *state = latest_state_;
        return true;
    }

    /**
     * @brief 等待 Franka state topic 可用。
     * @param timeout 超时时间。
     * @param state 输出第一帧可用 state。
     * @return 超时前收到 state 返回 true。
     */
    bool waitForState(double timeout, franka_msgs::FrankaState* state)
    {
        ros::Rate rate(100.0);
        const ros::Time deadline = ros::Time::now() + ros::Duration(timeout);
        while (ros::ok() && ros::Time::now() < deadline) {
            ros::spinOnce();
            if (latestState(state)) {
                return true;
            }
            rate.sleep();
        }
        return latestState(state);
    }

    /**
     * @brief 在当前静态姿态下采集一行均值样本。
     * @param sample_count raw wrench 样本数量。
     * @param sample_rate 采样频率。
     * @param wait_timeout 等待样本超时时间。
     * @param tcp_config TCP frame 固定外参。
     * @param sample 输出 CSV 所需静态样本。
     * @return 完整采满 sample_count 返回 true。
     */
    bool collectMeanSample(int sample_count,
                           double sample_rate,
                           double wait_timeout,
                           const tcp_frame::TcpFrameConfig& tcp_config,
                           FtSensorStaticSample* sample)
    {
        ros::Rate rate(std::max(1.0, sample_rate));
        const ros::Time deadline = ros::Time::now() + ros::Duration(wait_timeout);
        std::uint64_t last_wrench_sequence = 0;
        int collected = 0;
        Eigen::Vector3d force_sum = Eigen::Vector3d::Zero();
        Eigen::Vector3d torque_sum = Eigen::Vector3d::Zero();
        franka_msgs::FrankaState state_snapshot;

        while (ros::ok() && collected < sample_count && ros::Time::now() < deadline) {
            ros::spinOnce();

            geometry_msgs::WrenchStamped wrench_snapshot;
            bool has_new_wrench = false;
            bool has_state = false;
            {
                std::lock_guard<std::mutex> lock(mutex_);
                has_new_wrench = wrench_sequence_ > last_wrench_sequence;
                has_state = state_sequence_ > 0;
                if (has_new_wrench) {
                    wrench_snapshot = latest_wrench_;
                    last_wrench_sequence = wrench_sequence_;
                }
                if (has_state) {
                    state_snapshot = latest_state_;
                }
            }

            if (has_new_wrench && has_state) {
                force_sum += transformations::forceFromWrenchStamped(wrench_snapshot);
                torque_sum += transformations::torqueFromWrenchStamped(wrench_snapshot);
                ++collected;
            }
            rate.sleep();
        }

        if (collected != sample_count) {
            ROS_ERROR_STREAM("ft_sensor_auto_sampler: sample count " << collected << "/" << sample_count);
            return false;
        }

        sample->force_sensor = force_sum / static_cast<double>(collected);
        sample->torque_sensor = torque_sum / static_cast<double>(collected);
        const Eigen::Matrix4d transform_base_ee = transformations::transformFromFrankaArray(state_snapshot.O_T_EE);
        sample->rotation_base_tcp =
            tcp_frame::transformBaseTcp(transform_base_ee, tcp_config.transform_ee_tcp).block<3, 3>(0, 0);
        return true;
    }

private:
    mutable std::mutex mutex_;
    geometry_msgs::WrenchStamped latest_wrench_;
    franka_msgs::FrankaState latest_state_;
    std::uint64_t wrench_sequence_ = 0;
    std::uint64_t state_sequence_ = 0;
};

/**
 * @brief 将 XmlRpc 数值转换为 double。
 * @param value XmlRpc 参数值。
 * @param number 输出数值。
 * @return 类型是 int 或 double 时返回 true。
 */
bool xmlRpcNumber(XmlRpc::XmlRpcValue value, double* number)
{
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt) {
        *number = static_cast<int>(value);
        return true;
    }
    if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
        *number = static_cast<double>(value);
        return true;
    }
    return false;
}

/**
 * @brief 默认的 attachment body-frame 相对采样目标。
 * @return 12 个小幅目标，全部避开 attachment x 正方向。
 */
std::vector<lie_group::Vector6d> defaultTargetDeltas()
{
    const std::vector<std::vector<double>> values = {
        {0.0, 0.0, 0.0, 0.0, 0.0, 0.0},
        {-0.03, 0.0, 0.0, 0.0, 0.0, 0.0},
        {-0.02, 0.02, 0.0, 0.0, 0.0, 0.0},
        {-0.02, -0.02, 0.0, 0.0, 0.0, 0.0},
        {-0.02, 0.0, 0.02, 0.0, 0.0, 0.0},
        {-0.02, 0.0, -0.02, 0.0, 0.0, 0.0},
        {-0.02, 0.0, 0.0, 0.20, 0.0, 0.0},
        {-0.02, 0.0, 0.0, -0.20, 0.0, 0.0},
        {-0.02, 0.0, 0.0, 0.0, 0.20, 0.0},
        {-0.02, 0.0, 0.0, 0.0, -0.20, 0.0},
        {-0.02, 0.0, 0.0, 0.0, 0.0, 0.20},
        {-0.02, 0.0, 0.0, 0.0, 0.0, -0.20},
    };

    std::vector<lie_group::Vector6d> targets;
    targets.reserve(values.size());
    for (const std::vector<double>& row : values) {
        lie_group::Vector6d delta = lie_group::Vector6d::Zero();
        for (Eigen::Index index = 0; index < delta.size(); ++index) {
            delta[index] = row[static_cast<std::size_t>(index)];
        }
        targets.push_back(delta);
    }
    return targets;
}

/**
 * @brief 读取 attachment 相对目标列表。
 * @param node_handle 参数所在 NodeHandle。
 * @param targets 输出目标列表。
 * @return 参数格式正确时返回 true。
 */
bool readTargetDeltas(const ros::NodeHandle& node_handle, std::vector<lie_group::Vector6d>* targets)
{
    XmlRpc::XmlRpcValue target_list;
    if (!node_handle.getParam("relative_delta_body_list", target_list)) {
        *targets = defaultTargetDeltas();
        return true;
    }

    if (target_list.getType() != XmlRpc::XmlRpcValue::TypeArray) {
        ROS_ERROR("ft_sensor_auto_sampler: targets/relative_delta_body_list must be a list");
        return false;
    }

    targets->clear();
    for (int target_index = 0; target_index < target_list.size(); ++target_index) {
        XmlRpc::XmlRpcValue row = target_list[target_index];
        if (row.getType() != XmlRpc::XmlRpcValue::TypeArray || row.size() != 6) {
            ROS_ERROR_STREAM("ft_sensor_auto_sampler: target " << target_index << " must contain 6 numbers");
            return false;
        }

        lie_group::Vector6d delta = lie_group::Vector6d::Zero();
        for (int value_index = 0; value_index < row.size(); ++value_index) {
            double value = 0.0;
            if (!xmlRpcNumber(row[value_index], &value)) {
                ROS_ERROR_STREAM("ft_sensor_auto_sampler: target " << target_index << " contains non-number value");
                return false;
            }
            delta[value_index] = value;
        }
        targets->push_back(delta);
    }
    return !targets->empty();
}

/**
 * @brief 将 7 维关节向量转换为 ROS 数组。
 * @param joint_position 7 维关节角。
 * @return std::vector 形式关节角。
 */
std::vector<double> jointPositionToStd(const Vector7d& joint_position)
{
    std::vector<double> values;
    values.reserve(7);
    for (Eigen::Index index = 0; index < joint_position.size(); ++index) {
        values.push_back(joint_position[index]);
    }
    return values;
}

/**
 * @brief 计算当前关节角和目标关节角的最大绝对误差。
 * @param current 当前关节角。
 * @param target 目标关节角。
 * @return 最大绝对误差，单位 rad。
 */
double maxJointError(const Vector7d& current, const Vector7d& target)
{
    double max_error = 0.0;
    for (Eigen::Index index = 0; index < current.size(); ++index) {
        max_error = std::max(max_error, std::abs(current[index] - target[index]));
    }
    return max_error;
}

/**
 * @brief 写出静态样本 CSV 表头。
 * @param stream 输出流。
 */
void writeSamplesCsvHeader(std::ostream& stream)
{
    stream << "index,force_x,force_y,force_z,torque_x,torque_y,torque_z";
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            stream << ",R_base_tcp_" << row << col;
        }
    }
    stream << "\n";
}

/**
 * @brief 写出单个静态样本 CSV 行。
 * @param stream 输出流。
 * @param index 样本序号。
 * @param sample 静态样本。
 */
void writeSampleCsvRow(std::ostream& stream, std::size_t index, const FtSensorStaticSample& sample)
{
    stream << index << "," << sample.force_sensor.x() << "," << sample.force_sensor.y() << ","
           << sample.force_sensor.z() << "," << sample.torque_sensor.x() << "," << sample.torque_sensor.y() << ","
           << sample.torque_sensor.z();
    for (int row = 0; row < 3; ++row) {
        for (int col = 0; col < 3; ++col) {
            stream << "," << sample.rotation_base_tcp(row, col);
        }
    }
    stream << "\n";
}

/**
 * @brief 判断 CSV 文件是否已经有内容。
 * @param csv_path 样本 CSV 路径。
 * @return 文件存在且非空时返回 true。
 */
bool csvHasContent(const std::string& csv_path)
{
    std::ifstream file(csv_path);
    return file.good() && file.peek() != std::ifstream::traits_type::eof();
}

/**
 * @brief 读取当前 CSV 中已有样本数量。
 * @param csv_path 样本 CSV 路径。
 * @return 数据行数量，不包含表头。
 */
std::size_t countExistingSamples(const std::string& csv_path)
{
    std::ifstream file(csv_path);
    if (!file.good()) {
        return 0;
    }

    std::size_t count = 0;
    std::string line;
    bool header_skipped = false;
    while (std::getline(file, line)) {
        if (line.empty()) {
            continue;
        }
        if (!header_skipped) {
            header_skipped = true;
            continue;
        }
        ++count;
    }
    return count;
}

/**
 * @brief 根据配置初始化样本 CSV。
 * @param csv_path 样本 CSV 路径。
 * @param overwrite_samples true 时覆盖旧样本并写入表头。
 */
void prepareSamplesCsv(const std::string& csv_path, bool overwrite_samples)
{
    if (!overwrite_samples && csvHasContent(csv_path)) {
        return;
    }

    std::ofstream file(csv_path);
    writeSamplesCsvHeader(file);
}

/**
 * @brief 将一个静态样本追加到 CSV。
 * @param csv_path 样本 CSV 路径。
 * @param sample 静态样本。
 */
void appendSampleCsv(const std::string& csv_path, const FtSensorStaticSample& sample)
{
    const std::size_t existing_count = countExistingSamples(csv_path);
    const bool create_header = !csvHasContent(csv_path);
    std::ofstream file(csv_path, std::ios::app);
    if (create_header) {
        writeSamplesCsvHeader(file);
    }
    writeSampleCsvRow(file, existing_count, sample);
}

/**
 * @brief 带 ros::spinOnce 的等待。
 * @param duration 等待时长。
 */
void sleepWithSpin(double duration)
{
    ros::Rate rate(100.0);
    const ros::Time deadline = ros::Time::now() + ros::Duration(std::max(0.0, duration));
    while (ros::ok() && ros::Time::now() < deadline) {
        ros::spinOnce();
        rate.sleep();
    }
}

/**
 * @brief 发布单点关节轨迹。
 * @param publisher 轨迹命令 publisher。
 * @param joint_names 关节名。
 * @param goal 目标关节角。
 * @param start_delay 轨迹开始延时。
 * @param duration 轨迹时长。
 */
void publishJointTrajectory(const ros::Publisher& publisher,
                            const std::vector<std::string>& joint_names,
                            const Vector7d& goal,
                            double start_delay,
                            double duration)
{
    trajectory_msgs::JointTrajectory trajectory;
    trajectory.header.stamp = ros::Time::now() + ros::Duration(std::max(0.0, start_delay));
    trajectory.joint_names = joint_names;
    trajectory_msgs::JointTrajectoryPoint point;
    point.positions = jointPositionToStd(goal);
    point.velocities.assign(7, 0.0);
    point.time_from_start = ros::Duration(std::max(0.1, duration));
    trajectory.points.push_back(point);
    publisher.publish(trajectory);
}

/**
 * @brief 等待当前关节角到达目标附近。
 * @param latest_messages 最新 Franka state 缓存。
 * @param goal 目标关节角。
 * @param tolerance 最大关节误差阈值。
 * @param timeout 超时时间。
 * @return 超时前到达阈值内返回 true。
 */
bool waitForJointGoal(LatestMessages* latest_messages, const Vector7d& goal, double tolerance, double timeout)
{
    ros::Rate rate(50.0);
    const ros::Time deadline = ros::Time::now() + ros::Duration(timeout);
    while (ros::ok() && ros::Time::now() < deadline) {
        ros::spinOnce();
        franka_msgs::FrankaState state;
        if (latest_messages->latestState(&state)) {
            const Vector7d current = RobotModel::jointPositionFromFrankaState(state);
            if (maxJointError(current, goal) <= tolerance) {
                return true;
            }
        }
        rate.sleep();
    }
    return false;
}

/**
 * @brief 读取自动采样节点参数。
 * @param private_nh 节点私有 NodeHandle。
 * @param config 输出配置。
 * @return 参数读取成功返回 true。
 */
bool readConfig(const ros::NodeHandle& private_nh, AutoSamplerConfig* config)
{
    ros::NodeHandle topics_nh(private_nh, "topics");
    ros::NodeHandle model_nh(private_nh, "model");
    ros::NodeHandle frames_nh(private_nh, "frames");
    ros::NodeHandle tcp_nh(frames_nh, "tcp");
    ros::NodeHandle ik_nh(private_nh, "ik");
    ros::NodeHandle motion_nh(private_nh, "motion");
    ros::NodeHandle sampling_nh(private_nh, "sampling");
    ros::NodeHandle outputs_nh(private_nh, "outputs");
    ros::NodeHandle targets_nh(private_nh, "targets");

    topics_nh.param<std::string>("raw_wrench", config->raw_wrench_topic, config->raw_wrench_topic);
    topics_nh.param<std::string>("state", config->state_topic, config->state_topic);
    topics_nh.param<std::string>(
        "joint_trajectory_command", config->trajectory_command_topic, config->trajectory_command_topic);

    model_nh.param<std::string>("urdf_param", config->urdf_param, config->urdf_param);
    model_nh.param<std::string>("arm_id", config->arm_id, config->arm_id);
    model_nh.param<std::string>("base_frame", config->base_frame, config->base_frame);
    model_nh.param<std::string>("end_effector_frame", config->end_effector_frame, config->end_effector_frame);
    model_nh.getParam("joint_names", config->joint_names);

    ik_nh.param("max_iterations", config->ik_options.max_iterations, config->ik_options.max_iterations);
    ik_nh.param("tolerance", config->ik_options.tolerance, config->ik_options.tolerance);
    ik_nh.param("damping", config->ik_options.damping, config->ik_options.damping);
    ik_nh.param("step_size", config->ik_options.step_size, config->ik_options.step_size);

    motion_nh.param("command_start_delay", config->command_start_delay, config->command_start_delay);
    motion_nh.param("move_duration", config->move_duration, config->move_duration);
    motion_nh.param("goal_wait_timeout", config->goal_wait_timeout, config->goal_wait_timeout);
    motion_nh.param("joint_goal_tolerance", config->joint_goal_tolerance, config->joint_goal_tolerance);
    motion_nh.param("settle_time", config->settle_time, config->settle_time);

    sampling_nh.param("sample_count", config->sample_count, config->sample_count);
    sampling_nh.param("sample_rate", config->sample_rate, config->sample_rate);
    sampling_nh.param("wait_timeout", config->sample_wait_timeout, config->sample_wait_timeout);

    outputs_nh.param<std::string>("samples_csv_path", config->samples_csv_path, config->samples_csv_path);
    outputs_nh.param("overwrite_samples", config->overwrite_samples, config->overwrite_samples);

    return tcp_frame::readTcpFrameParameters(tcp_nh, &config->tcp_config) &&
           readTargetDeltas(targets_nh, &config->relative_delta_body_list);
}

}  // 匿名命名空间

/**
 * @brief FT sensor 自动多姿态采样节点入口。
 * @param argc 命令行参数数量。
 * @param argv 命令行参数数组。
 * @return 采样成功返回 0，IK、运动或采样失败返回非零。
 */
int main(int argc, char** argv)
{
    ros::init(argc, argv, "ft_sensor_auto_sampler");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    AutoSamplerConfig config;
    if (!readConfig(private_nh, &config)) {
        return 1;
    }

    std::string urdf_xml;
    if (!ros::param::get(config.urdf_param, urdf_xml) || urdf_xml.empty()) {
        ROS_FATAL_STREAM("ft_sensor_auto_sampler: missing URDF param " << config.urdf_param);
        return 1;
    }

    RobotModelConfig robot_model_config;
    robot_model_config.urdf_xml = urdf_xml;
    robot_model_config.arm_id = config.arm_id;
    robot_model_config.joint_names = config.joint_names;
    robot_model_config.base_frame = config.base_frame;
    robot_model_config.end_effector_frame = config.end_effector_frame;
    RobotModel robot_model(robot_model_config);

    LatestMessages latest_messages;
    ros::Subscriber wrench_subscriber =
        nh.subscribe(config.raw_wrench_topic, 50, &LatestMessages::wrenchCallback, &latest_messages);
    ros::Subscriber state_subscriber =
        nh.subscribe(config.state_topic, 50, &LatestMessages::stateCallback, &latest_messages);
    ros::Publisher trajectory_publisher =
        nh.advertise<trajectory_msgs::JointTrajectory>(config.trajectory_command_topic, 1);

    ROS_INFO_STREAM("ft_sensor_auto_sampler: waiting for state topic " << config.state_topic);
    franka_msgs::FrankaState startup_state;
    if (!latest_messages.waitForState(config.sample_wait_timeout, &startup_state)) {
        ROS_FATAL("ft_sensor_auto_sampler: no Franka state received");
        return 1;
    }

    sleepWithSpin(0.5);
    prepareSamplesCsv(config.samples_csv_path, config.overwrite_samples);

    const Eigen::Matrix4d transform_base_ee_start = transformations::transformFromFrankaArray(startup_state.O_T_EE);
    const Eigen::Matrix4d transform_base_tcp_start =
        tcp_frame::transformBaseTcp(transform_base_ee_start, config.tcp_config.transform_ee_tcp);
    const Eigen::Matrix4d transform_tcp_ee = config.tcp_config.transform_ee_tcp.inverse();

    ROS_INFO_STREAM("ft_sensor_auto_sampler: target count = " << config.relative_delta_body_list.size());
    ROS_INFO_STREAM("ft_sensor_auto_sampler: samples CSV = " << config.samples_csv_path);

    for (std::size_t target_index = 0; ros::ok() && target_index < config.relative_delta_body_list.size();
         ++target_index) {
        const lie_group::Vector6d& delta = config.relative_delta_body_list[target_index];
        const Eigen::Matrix4d transform_base_tcp_target = transform_base_tcp_start * lie_group::expTransform(delta);
        const Eigen::Matrix4d transform_base_ee_target = transform_base_tcp_target * transform_tcp_ee;

        franka_msgs::FrankaState state_before_ik;
        if (!latest_messages.waitForState(config.sample_wait_timeout, &state_before_ik)) {
            ROS_FATAL("ft_sensor_auto_sampler: no Franka state before IK");
            return 1;
        }

        const Vector7d seed = RobotModel::jointPositionFromFrankaState(state_before_ik);
        Vector7d joint_goal = Vector7d::Zero();
        double ik_error = 0.0;
        if (!robot_model.inverseKinematics(
                transform_base_ee_target, seed, config.ik_options, &joint_goal, &ik_error)) {
            ROS_FATAL_STREAM("ft_sensor_auto_sampler: IK failed at target " << target_index
                                                                            << ", error = " << ik_error);
            return 1;
        }

        ROS_INFO_STREAM("ft_sensor_auto_sampler: moving to target " << (target_index + 1) << "/"
                                                                    << config.relative_delta_body_list.size()
                                                                    << ", IK error = " << ik_error);
        publishJointTrajectory(trajectory_publisher,
                               config.joint_names,
                               joint_goal,
                               config.command_start_delay,
                               config.move_duration);

        if (!waitForJointGoal(
                &latest_messages, joint_goal, config.joint_goal_tolerance, config.goal_wait_timeout)) {
            ROS_FATAL_STREAM("ft_sensor_auto_sampler: target " << target_index
                                                               << " joint goal timeout, tolerance = "
                                                               << config.joint_goal_tolerance);
            return 1;
        }
        sleepWithSpin(config.settle_time);

        FtSensorStaticSample sample;
        if (!latest_messages.collectMeanSample(config.sample_count,
                                               config.sample_rate,
                                               config.sample_wait_timeout,
                                               config.tcp_config,
                                               &sample)) {
            ROS_FATAL_STREAM("ft_sensor_auto_sampler: failed to sample target " << target_index);
            return 1;
        }
        appendSampleCsv(config.samples_csv_path, sample);
        ROS_INFO_STREAM("ft_sensor_auto_sampler: appended sample " << target_index
                                                                   << ", force_S = "
                                                                   << sample.force_sensor.transpose()
                                                                   << ", torque_S = "
                                                                   << sample.torque_sensor.transpose());
    }

    ROS_INFO_STREAM("ft_sensor_auto_sampler: sampling finished, CSV = " << config.samples_csv_path);
    return 0;
}
