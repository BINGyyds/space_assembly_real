#include <algorithm>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <utility>

#include <controller_manager_msgs/ListControllers.h>
#include <ros/ros.h>
#include <space_assembly_common/lie_group.h>
#include <space_assembly_common/ros_params.h>
#include <space_assembly_msgs/PlannerCommand.h>
#include <space_assembly_msgs/PlannerStatus.h>
#include <xmlrpcpp/XmlRpcValue.h>
#include <yaml-cpp/yaml.h>

namespace {

namespace lie = space_assembly_common::lie_group;
namespace ros_params = space_assembly_common::ros_params;

/**
 * @brief 将配置中的目标类型字符串转换成 PlannerCommand 枚举。
 * @param name 目标类型名称。
 * @return PlannerCommand target_type 常量。
 */
std::uint8_t parseTargetType(const std::string &name) {
    if (name == "absolute") {
        return space_assembly_msgs::PlannerCommand::TARGET_TYPE_ABSOLUTE;
    }
    if (name == "hold_current_tcp") {
        return space_assembly_msgs::PlannerCommand::TARGET_TYPE_HOLD_CURRENT_TCP;
    }
    return space_assembly_msgs::PlannerCommand::TARGET_TYPE_RELATIVE_TO_CURRENT_TCP;
}

YAML::Node xmlRpcToYaml(const XmlRpc::XmlRpcValue &value) {
    switch (value.getType()) {
    case XmlRpc::XmlRpcValue::TypeBoolean:
        return YAML::Node(static_cast<bool>(value));
    case XmlRpc::XmlRpcValue::TypeInt:
        return YAML::Node(static_cast<int>(value));
    case XmlRpc::XmlRpcValue::TypeDouble:
        return YAML::Node(static_cast<double>(value));
    case XmlRpc::XmlRpcValue::TypeString:
        return YAML::Node(static_cast<std::string>(value));
    case XmlRpc::XmlRpcValue::TypeArray: {
        YAML::Node node(YAML::NodeType::Sequence);
        for (int index = 0; index < value.size(); ++index) {
            node.push_back(xmlRpcToYaml(value[index]));
        }
        return node;
    }
    case XmlRpc::XmlRpcValue::TypeStruct: {
        YAML::Node node(YAML::NodeType::Map);
        for (auto it = value.begin(); it != value.end(); ++it) {
            node[it->first] = xmlRpcToYaml(it->second);
        }
        return node;
    }
    default:
        return YAML::Node();
    }
}

std::string readOptionsYaml(ros::NodeHandle &node_handle) {
    XmlRpc::XmlRpcValue value;
    if (!node_handle.getParam("options_yaml", value)) {
        return "";
    }
    if (value.getType() == XmlRpc::XmlRpcValue::TypeString) {
        return static_cast<std::string>(value);
    }

    const YAML::Node node = xmlRpcToYaml(value);
    YAML::Emitter emitter;
    emitter << node;
    if (!emitter.good()) {
        throw std::runtime_error("trajectory_runtime failed to serialize default_command/options_yaml");
    }
    return std::string(emitter.c_str());
}

} // namespace

/**
 * @brief 轨迹跟踪运行时编排节点。
 *
 * 节点不连接 Franka FCI，也不生成轨迹；它只等待 torque controller 和 planner 就绪，
 * 然后发布一次 PlannerCommand，让常驻 planner 在正确时序下生成 ReferenceTrajectory。
 */
class TrajectoryRuntime {
public:
    /**
     * @brief 构造 runtime 节点并建立 planner command/status 通信。
     * @param nh 全局 NodeHandle。
     * @param private_nh 私有 NodeHandle。
     */
    TrajectoryRuntime(ros::NodeHandle nh, ros::NodeHandle private_nh)
        : nh_(std::move(nh)), private_nh_(std::move(private_nh)) {
        loadParameters();
        planner_status_subscriber_ =
            nh_.subscribe(planner_status_topic_, 10, &TrajectoryRuntime::plannerStatusCallback, this);
        command_publisher_ = nh_.advertise<space_assembly_msgs::PlannerCommand>(planner_command_topic_, 1, false);
    }

    /**
     * @brief 执行一次运行时编排流程。
     * @return controller 和 planner 就绪且 command 已发布返回 true。
     */
    bool run() {
        if (!waitForControllerRunning()) {
            return false;
        }
        if (!waitForPlannerReady()) {
            return false;
        }

        const space_assembly_msgs::PlannerCommand command = makeCommand();
        ROS_INFO_STREAM("trajectory_runtime: publishing planner command `" << command.command_id << "` to "
                                                                            << planner_command_topic_);
        command_publisher_.publish(command);

        if (!waitForPlannerResult(command.command_id)) {
            return false;
        }
        return true;
    }

private:
    /**
     * @brief 读取 controller 等待参数、planner topic 和默认 PlannerCommand。
     */
    void loadParameters() {
        ros::NodeHandle topics_nh(private_nh_, "topics");
        ros::NodeHandle controller_nh(private_nh_, "controller");
        ros::NodeHandle planner_nh(private_nh_, "planner_runtime");
        ros::NodeHandle default_command_nh(private_nh_, "default_command");

        topics_nh.param<std::string>("command", planner_command_topic_, "/space_assembly/planner/command");
        topics_nh.param<std::string>("status", planner_status_topic_, "/space_assembly/planner/status");

        controller_nh.param<std::string>("name", controller_name_, "space_assembly_controller");
        controller_nh.param<std::string>("manager_ns", controller_manager_ns_, "/controller_manager");
        controller_nh.param("wait_timeout", controller_wait_timeout_, controller_wait_timeout_);

        planner_nh.param("wait_timeout", planner_wait_timeout_, planner_wait_timeout_);
        planner_nh.param("result_timeout", planner_result_timeout_, planner_result_timeout_);

        default_command_nh.param<std::string>("command_id", command_id_, "trajectory_default");
        default_command_nh.param<std::string>("planner_id", planner_id_, "");
        default_command_nh.param<std::string>("task_id", task_id_, "");
        default_command_nh.param<std::string>("target_type", target_type_, "relative_to_current_tcp");
        default_command_nh.param<std::string>("preferred_controller", preferred_controller_, "imp");
        options_yaml_ = readOptionsYaml(default_command_nh);
        default_command_nh.param<std::string>("detail", detail_, "");
        default_command_nh.param("hold_position", hold_position_, hold_position_);
        if (!ros_params::readVector6Param(default_command_nh, "relative_delta_body", lie::Vector6d::Zero(),
                                          &relative_delta_body_)) {
            throw std::runtime_error("trajectory_runtime failed to read default_command/relative_delta_body");
        }

        controller_wait_timeout_ = std::max(0.1, controller_wait_timeout_);
        planner_wait_timeout_ = std::max(0.1, planner_wait_timeout_);
        planner_result_timeout_ = std::max(0.1, planner_result_timeout_);
    }

    /**
     * @brief 缓存 planner 状态，用于判断规划是否成功发布 trajectory。
     * @param message PlannerStatus 消息。
     */
    void plannerStatusCallback(const space_assembly_msgs::PlannerStatusConstPtr &message) {
        latest_planner_status_ = *message;
        has_planner_status_ = true;
    }

    /**
     * @brief 等待 controller_manager 中指定 torque controller 进入 running。
     * @return controller running 返回 true。
     */
    bool waitForControllerRunning() const {
        const std::string service_name = controller_manager_ns_ + "/list_controllers";
        ROS_INFO_STREAM("trajectory_runtime: waiting for controller `" << controller_name_ << "` to be running");
        if (!ros::service::waitForService(service_name, ros::Duration(controller_wait_timeout_))) {
            ROS_ERROR_STREAM("trajectory_runtime: service `" << service_name << "` is not available");
            return false;
        }

        ros::NodeHandle nh;
        ros::ServiceClient client = nh.serviceClient<controller_manager_msgs::ListControllers>(service_name);
        const ros::Time deadline = ros::Time::now() + ros::Duration(controller_wait_timeout_);
        ros::Rate rate(10.0);
        while (ros::ok() && ros::Time::now() < deadline) {
            controller_manager_msgs::ListControllers request;
            if (client.call(request)) {
                for (const auto &controller : request.response.controller) {
                    if (controller.name == controller_name_ && controller.state == "running") {
                        ROS_INFO_STREAM("trajectory_runtime: controller `" << controller_name_ << "` is running");
                        return true;
                    }
                }
            }
            rate.sleep();
        }

        ROS_ERROR_STREAM("trajectory_runtime: timeout waiting for controller `" << controller_name_ << "`");
        return false;
    }

    /**
     * @brief 等待 planner 订阅 command topic。
     * @return planner command subscriber 已连接返回 true。
     */
    bool waitForPlannerReady() {
        ROS_INFO_STREAM("trajectory_runtime: waiting for planner subscriber on " << planner_command_topic_);
        const ros::Time deadline = ros::Time::now() + ros::Duration(planner_wait_timeout_);
        ros::Rate rate(10.0);
        while (ros::ok() && ros::Time::now() < deadline) {
            ros::spinOnce();
            if (command_publisher_.getNumSubscribers() > 0) {
                const std::string status = has_planner_status_ ? latest_planner_status_.state : "unknown";
                ROS_INFO_STREAM("trajectory_runtime: planner is ready, status=" << status);
                return true;
            }
            rate.sleep();
        }

        ROS_ERROR_STREAM("trajectory_runtime: timeout waiting for planner subscriber on " << planner_command_topic_);
        return false;
    }

    /**
     * @brief 根据配置构造一次 PlannerCommand。
     * @return 待发布给 planner 的命令。
     */
    space_assembly_msgs::PlannerCommand makeCommand() const {
        space_assembly_msgs::PlannerCommand command;
        command.header.stamp = ros::Time::now();
        command.command_id = command_id_;
        command.planner_id = planner_id_;
        command.task_id = task_id_;
        command.target_type = parseTargetType(target_type_);
        command.hold_position = hold_position_;
        command.preferred_controller = preferred_controller_;
        command.options_yaml = options_yaml_;
        for (std::size_t index = 0; index < lie::kTaskDof; ++index) {
            command.relative_delta_body[index] = relative_delta_body_[static_cast<Eigen::Index>(index)];
        }
        command.detail = detail_;
        return command;
    }

    /**
     * @brief 等待 planner 对当前 command 给出 ready/error 状态。
     * @param command_id 当前命令 ID。
     * @return planner 明确报错返回 false，其余可继续运行场景返回 true。
     */
    bool waitForPlannerResult(const std::string &command_id) {
        const ros::Time deadline = ros::Time::now() + ros::Duration(planner_result_timeout_);
        ros::Rate rate(20.0);
        while (ros::ok() && ros::Time::now() < deadline) {
            ros::spinOnce();
            if (has_planner_status_ && latest_planner_status_.active_command_id == command_id) {
                if (latest_planner_status_.state == "ready") {
                    ROS_INFO_STREAM("trajectory_runtime: planner published trajectory for `" << command_id << "`");
                    return true;
                }
                if (latest_planner_status_.state == "error") {
                    ROS_ERROR_STREAM("trajectory_runtime: planner failed for `" << command_id
                                                                                << "`, detail="
                                                                                << latest_planner_status_.detail);
                    return false;
                }
            }
            rate.sleep();
        }

        ROS_WARN_STREAM("trajectory_runtime: planner result timeout for `" << command_id
                                                                           << "`, command was already published");
        return true;
    }

    ros::NodeHandle nh_;
    ros::NodeHandle private_nh_;
    std::string planner_command_topic_;
    std::string planner_status_topic_;
    std::string controller_name_;
    std::string controller_manager_ns_;
    double controller_wait_timeout_ = 30.0;
    double planner_wait_timeout_ = 30.0;
    double planner_result_timeout_ = 10.0;
    std::string command_id_;
    std::string planner_id_;
    std::string task_id_;
    std::string target_type_;
    std::string preferred_controller_ = "imp";
    std::string options_yaml_;
    std::string detail_;
    bool hold_position_ = true;
    lie::Vector6d relative_delta_body_ = lie::Vector6d::Zero();
    bool has_planner_status_ = false;
    space_assembly_msgs::PlannerStatus latest_planner_status_;
    ros::Subscriber planner_status_subscriber_;
    ros::Publisher command_publisher_;
};

int main(int argc, char **argv) {
    ros::init(argc, argv, "trajectory_runtime");
    ros::NodeHandle nh;
    ros::NodeHandle private_nh("~");

    try {
        TrajectoryRuntime runtime(nh, private_nh);
        return runtime.run() ? 0 : 1;
    } catch (const std::exception &error) {
        ROS_FATAL_STREAM("trajectory_runtime: " << error.what());
        return 1;
    }
}
