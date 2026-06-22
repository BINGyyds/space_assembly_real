/*
Reference:
  https://github.com/frankaemika/franka_ros/blob/develop/franka_example_controllers/src/cartesian_impedance_example_controller.cpp
*/

#include "on_orbit_control/hqp_ac_controller.h"
#include <Eigen/src/Core/Matrix.h>
#include <iostream>
#include <serl_franka_controllers/variable_cartesian_admittance_joint_vel_controller.h>

#include <cmath>
#include <memory>

#include <controller_interface/controller_base.h>
#include <franka/robot_state.h>
#include <pluginlib/class_list_macros.h>
#include <ros/ros.h>

#include <ros/console.h>
#include <serl_franka_controllers/pseudo_inversion.h>

#include <geometry_msgs/PoseStamped.h>    // 新增：用于目标位姿 topic
#include <std_msgs/Float32MultiArray.h>   // 发布矩阵用

#include <chrono>


//#include <franka_msgs/SetFullCollisionBehavior.h>  //机器人碰撞行为待添加

static double time_now()
{
    using namespace std::chrono;
    return duration<double>(system_clock::now().time_since_epoch()).count();
}

namespace serl_franka_controllers {

bool VariableCartesianAdmittanceJointVelController::init(hardware_interface::RobotHW* robot_hw,
                                                         ros::NodeHandle&             node_handle)
{

    publisher_franka_jacobian_.init(node_handle, "franka_jacobian", 1);

#pragma region arm_id joint_names
    std::string arm_id;
    if (!node_handle.getParam("arm_id", arm_id)) {
        ROS_ERROR_STREAM("CartesianImpedanceController: Could not read parameter arm_id");
        return false;
    }
    std::vector<std::string> joint_names;
    if (!node_handle.getParam("joint_names", joint_names) || joint_names.size() != 7) {
        ROS_ERROR("CartesianImpedanceController: Invalid or no joint_names parameters provided, "
                  "aborting controller init!");
        return false;
    }
#pragma endregion

#pragma region model_handle_
    auto* model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
    if (model_interface == nullptr) {
        ROS_ERROR_STREAM("CartesianImpedanceController: Error getting model interface from hardware");
        return false;
    }
    try {
        model_handle_ = std::make_unique<franka_hw::FrankaModelHandle>(model_interface->getHandle(arm_id + "_model"));
    }
    catch (hardware_interface::HardwareInterfaceException& ex) {
        ROS_ERROR_STREAM("CartesianImpedanceController: Exception getting model handle from interface: " << ex.what());
        return false;
    }
#pragma endregion

#pragma region state_handle_
    auto* state_interface = robot_hw->get<franka_hw::FrankaStateInterface>();
    if (state_interface == nullptr) {
        ROS_ERROR_STREAM("CartesianImpedanceController: Error getting state interface from hardware");
        return false;
    }
    try {
        state_handle_ = std::make_unique<franka_hw::FrankaStateHandle>(state_interface->getHandle(arm_id + "_robot"));
    }
    catch (hardware_interface::HardwareInterfaceException& ex) {
        ROS_ERROR_STREAM("CartesianImpedanceController: Exception getting state handle from interface: " << ex.what());
        return false;
    }
#pragma endregion

#pragma region velocity_joint_handles_
    velocity_joint_interface_ = robot_hw->get<hardware_interface::VelocityJointInterface>();
    if (velocity_joint_interface_ == nullptr) {
        ROS_ERROR("JointVelocityExampleController: Error getting velocity joint interface from hardware!");
        return false;
    }
    velocity_joint_handles_.resize(7);
    for (size_t i = 0; i < 7; ++i) {
        try {
            velocity_joint_handles_[i] = velocity_joint_interface_->getHandle(joint_names[i]);
        }
        catch (const hardware_interface::HardwareInterfaceException& ex) {
            ROS_ERROR_STREAM("JointVelocityExampleController: Exception getting joint handles: " << ex.what());
            return false;
        }
    }
#pragma endregion

    //设置碰撞行为
    setCollisionBehavior(node_handle);

    dynamic_reconfigure_compliance_param_node_ =
        ros::NodeHandle("cartesian_impedance_controllerdynamic_reconfigure_compliance_param_node");

    dynamic_server_compliance_param_ =
        std::make_unique<dynamic_reconfigure::Server<serl_franka_controllers::compliance_paramConfig>>(
            dynamic_reconfigure_compliance_param_node_);

    dynamic_server_compliance_param_->setCallback(
        boost::bind(&VariableCartesianAdmittanceJointVelController::complianceParamCallback, this, _1, _2));

    // 新增：订阅上层下发的目标末端位姿
    sub_equilibrium_pose_ =
        node_handle.subscribe("equilibrium_pose",
                              20,
                              &VariableCartesianAdmittanceJointVelController::equilibriumPoseCallback,
                              this,
                              ros::TransportHints().reliable().tcpNoDelay());

    // SpaceMouse 数据
    sub_space_mouse_data_ =
        node_handle.subscribe("/space_mouse_data",
                              1,
                              &VariableCartesianAdmittanceJointVelController::SpaceMouseDataCallback,
                              this,
                              ros::TransportHints().reliable().tcpNoDelay());

    // Finish reset 数据
    finish_pose_controller_data_ =
        node_handle.subscribe("/rest_topic",
                              1,
                              &VariableCartesianAdmittanceJointVelController::FinishPoseControllerDataCallback,
                              this,
                              ros::TransportHints().reliable().tcpNoDelay());

    // 触觉数据走单独的 callback_queue
    auto tactile_force_callback_ops = ros::SubscribeOptions::create<std_msgs::Float32MultiArray>(
        "/tactile_force",
        1,
        boost::bind(
            &VariableCartesianAdmittanceJointVelController::TactileForceCallback, this, boost::placeholders::_1),
        ros::VoidConstPtr(),
        &tactile_force_callback_queue);
    tactile_force_callback_ops.transport_hints = ::ros::TransportHints().tcpNoDelay();
    tactile_force_sub                          = node_handle.subscribe(tactile_force_callback_ops);

    // 发布触觉力的 raw 数据出去（被 SpaceMouse 触发）
    tactile_force_pub_ = node_handle.advertise<std_msgs::Float32MultiArray>("/tactile_force_triggered", 1);

    // 加载刚度和阻尼参数
    auto stiffness_damping =
        makeCartesianStiffnessDamping(Eigen::Vector3d(1000, 1000, 80),
                                      Eigen::Vector3d(20.0, 20.0, 20.0),
                                      Eigen::Vector3d(100.0, 100.0, 300.0),
                                      Eigen::Vector3d(10.0, 10.0, 10.0));

    cartesian_stiffness_        = stiffness_damping.first;
    cartesian_damping_         = stiffness_damping.second;
    cartesian_stiffness_target_ = cartesian_stiffness_;
    cartesian_damping_target_   = cartesian_damping_;

    // gripper = std::make_unique<franka::Gripper>("192.168.1.100");
    // gripper->move(0.01, 0.1);

    // 默认在顺从模式（未走目标位姿）
    goal_active_ = false;

    // ===== tactile low-pass filter config (hard-coded) =====
    const double tactile_alpha = 0.9;   // 0<alpha<=1, smaller = smoother but more delay
    for (auto& f : tactile_force_filters_) {
        f.setAlpha(tactile_alpha);
        f.reset();
    }
    tactile_force_filtered_.setZero();   //滤波值
    tactile_force_raw.setZero();         //原始值
    tactile_force_0.setZero();           // 0偏值


    const double joint_vel_cmd_alpha = 0.2;   //关节空间速度滤波参数
    for (auto& f : joint_vel_cmd_filters_) {
        f.setAlpha(joint_vel_cmd_alpha);
        f.reset();
    }
    joint_vel_cmd_filtered_.setZero();

    const double space_mouse_data_alpha = 0.5;   //关节空间速度滤波参数
    for (auto& f : space_mouse_filters_) {
        f.setAlpha(space_mouse_data_alpha);
        f.reset();
    }
    joint_vel_cmd_filtered_.setZero();


    flag_first_tactile_force_callback = true;

    return true;
}

void VariableCartesianAdmittanceJointVelController::starting(const ros::Time& /*time*/)
{

    franka::RobotState                      initial_state = state_handle_->getRobotState();
    Eigen::Map<Eigen::Matrix<double, 7, 1>> q_initial(initial_state.q.data());
    q_init = q_initial;

    Eigen::Matrix4d init_Tr = Eigen::Matrix4d::Map(initial_state.O_T_EE.data());
    tool_cal_imp.init(init_Tr, Eigen::MatrixXd::Zero(4, 4));

    T_target = init_Tr;

    goal_active_ = false;

    for (auto& f : tactile_force_filters_)
        f.reset();
    tactile_force_filtered_.setZero();
    tactile_force_raw.setZero();
    flag_first_tactile_force_callback = true;

    // 关节速度&SpaceMouse滤波器重置，避免上一次运行残留
    for (auto& f : joint_vel_cmd_filters_) {
        f.reset();
    }
    joint_vel_cmd_filtered_.setZero();

    for (auto& f : space_mouse_filters_) {
        f.reset();
    }
    space_mouse_filtered_.setZero();
    space_mouse_data.setZero();
    time_SpaceMouseDataCallback = 0.0;

    // ===== 重置标定状态 =====
    eef_wrench_bias_inited_ = false;
    eef_bias_sample_count_  = 0;
    F_ext_bias_sum_.setZero();
    F_ext_bias_.setZero();

    // 确保一开始发 0 速度，安全第一
    for (auto& handle : velocity_joint_handles_) {
        handle.setCommand(0.0);
    }
}

// ==================== 核心控制循环 ====================
void VariableCartesianAdmittanceJointVelController::update(const ros::Time& time, const ros::Duration& /*period*/)
{
    // 1. 读取当前状态
    franka::RobotState robot_state = state_handle_->getRobotState();
    jacobian_array                 = model_handle_->getZeroJacobian(franka::Frame::kEndEffector);
    publishZeroJacobian(time);

    Eigen::Map<Eigen::Matrix<double, 7, 1>> dq(robot_state.dq.data());   // 关节角速度

    Eigen::Map<Eigen::Matrix<double, 7, 1>> tau_ext(robot_state.tau_ext_hat_filtered.data());

    ROS_INFO_STREAM_THROTTLE(1.0, "joint ext tau: " << tau_ext.transpose());

    Eigen::Map<Eigen::Matrix<double, 6, 1>> F_ext_raw(robot_state.O_F_ext_hat_K.data());

    // ===更新末端wrench
    Eigen::Matrix<double, 6, 1> F_ext_corrected;
    F_ext_corrected.setZero();
    update_eef_wrench(F_ext_corrected, F_ext_raw);

    ROS_INFO_STREAM_THROTTLE(1.0, "eef ext force: " << -F_ext_corrected.transpose());

    // SpaceMouse 超时归零
    time_SpaceMouseDataCallback += 0.001;
    if (time_SpaceMouseDataCallback > 0.001) {
        space_mouse_data = Eigen::MatrixXd::Zero(6, 1);
    }

    Eigen::Map<Eigen::Matrix<double, 7, 1>> q(robot_state.q.data());
    Eigen::Matrix4d                         T = Eigen::Matrix4d::Map(robot_state.O_T_EE.data());

    // 用 jacobian_array 构造 J
    Eigen::Map<Eigen::Matrix<double, 6, 7>> J(jacobian_array.data());

    Eigen::Matrix<double, 6, 1> xdot;
    xdot = J * dq;

    // 2. 跑一条触觉回调（非阻塞）
    tactile_force_callback_queue.callOne();

    // 3. 触觉力从工具坐标系变到基坐标系 —— 使用 **原始的 tactile_force_raw** 做控制
    // Eigen::MatrixXd tactile_force = Eigen::MatrixXd::Zero(6, 1);
    tactile_force = Eigen::MatrixXd::Zero(6, 1);

    if (is_tactile_bias_initialized_) {
        tactile_force.block<3, 1>(0, 0) = T.block<3, 3>(0, 0) * tactile_force_filtered_.block<3, 1>(0, 0);
    }

    // tactile_force.block<3,1>(3,0) =
    //     T.block<3,3>(0,0) * tactile_force_raw.block<3,1>(3,0);

    tactile_force.block<3, 1>(3, 0) = tactile_force_filtered_.block<3, 1>(3, 0);

    // ROS_INFO_STREAM_THROTTLE(1.0, "tactile force filtered (base frame): " << tactile_force.transpose());


    // publishTactileForceRawOnce();   // 往上层发送一个base frame的tactile force

    // 4. SpaceMouse 生成期望力/力矩 —— 恢复原来的增益
    Eigen::MatrixXd Fd = (Eigen::MatrixXd(6, 1) << 6, 6, 6, 1, 1, 1).finished().asDiagonal() * space_mouse_data;

    // 对 T_goal 做一些处理

    for (int i = 0; i < 6; ++i) {
        space_mouse_filtered_(i, 0) = space_mouse_filters_[i].update(space_mouse_data(i, 0));
    }

    // 六个方向的增益
    Eigen::Vector3d kv(1.0, 1.0, 1.0);
    Eigen::Vector3d kw(4.0, 4.0, 4.0);

    spaceMouseTargetUpdate(space_mouse_filtered_, T_target, kv, kw, 0.001);

    // 5. 合成总外力 delta_F
    Eigen::MatrixXd delta_F = Eigen::MatrixXd::Zero(6, 1);
    delta_F.block<3, 1>(0, 0) =
        tactile_force.block<3, 1>(0, 0);   //
                                           // tactile_force.block<3,1>(0,0); //+ Fd.block<3,1>(0,0);

    delta_F.block<2, 1>(0, 0).setZero();   // xy 平移不受力

    if (delta_F(2, 0) < 0.0) {
        delta_F(2, 0) = 0.0;   // z方向只允许正向力
    }
    delta_F.block<3, 1>(3, 0).setZero();
    // delta_F.block<3,1>(3,0) = Fd.block<3,1>(3,0);

    ROS_INFO_STREAM_THROTTLE(.1, "z_delta_F: " << delta_F(2,0));

    // 加个topic 发布 tactile_force_filtered_(2,0) 即 z 方向力
    // 发布单独的 z 方向触觉力（Float32MultiArray，1x1）
    std_msgs::Float32MultiArray z_msg;
    z_msg.layout.dim.resize(2);
    z_msg.layout.dim[0].label  = "rows";
    z_msg.layout.dim[0].size   = 1;
    z_msg.layout.dim[0].stride = 1;
    z_msg.layout.dim[1].label  = "cols";
    z_msg.layout.dim[1].size   = 1;
    z_msg.layout.dim[1].stride = 1;
    z_msg.data.resize(1);
    z_msg.data[0] = static_cast<float>(delta_F(2, 0));
    tactile_force_pub_.publish(z_msg);


    double M_pos = 2.0;   // N/m
    double M_ori = 1.0;   // Nm/rad

    Eigen::Matrix<double, 6, 6> cartesian_mass_;
    cartesian_mass_.setZero();
    cartesian_mass_.diagonal() << M_pos, M_pos, M_pos, M_ori, M_ori, M_ori;

    tool_cal_imp.admittance_update(cartesian_mass_,
                                   cartesian_damping_,
                                   cartesian_stiffness_,
                                   delta_F,
                                   T_target,
                                   Eigen::MatrixXd::Zero(4, 4),
                                   Eigen::MatrixXd::Zero(4, 4),
                                   0.001);
    // ****************************************** 控制 T-> T_r *******************************//
    // 当前虚拟末端位姿作为参考位姿 tool_cal_imp.Tr;
    Eigen::Matrix4d T_ref = tool_cal_imp.Tr;

    const double K_task_p = 5.0;  // 控制器增益

    const double K_task_v = 2.0;

    const double K_null = 10.0;   // 10.0;\


    // Eigen::MatrixXd J_inv = J.completeOrthogonalDecomposition().pseudoInverse();
    // Eigen::Matrix<double,6,1> delta_x = tool_cal_imp.T_to_se3(T_ref * T.inverse());

    // Eigen::Matrix<double, 6, 1> v_cmd = K_task_p * delta_x;

    // Eigen::MatrixXd dq_null = K_null * (Eigen::MatrixXd::Identity(7,7) - J_inv * J) * (q_init - q);
    
    // Eigen::MatrixXd dq_c = J_inv * v_cmd  + dq_null;

    PoseCtrlExtras ex(J, q, q_init, dq);
    ex.goal_active  = goal_active_;
    ex.goal_reached = goal_reached_;
    Eigen::Matrix<double, 7, 1> dq_c = computePoseCtrlDQ(T, T_ref, K_task_p, K_task_v, K_null, ex);

    // 写回状态
    // goal_active_  = ex.goal_active;
    // goal_reached_ = ex.goal_reached;

    const double max_dq = 0.3;

    // 对关节速度指令进行滤波
    for (int i = 0; i < 7; ++i) {
        joint_vel_cmd_filtered_(i, 0) = joint_vel_cmd_filters_[i].update(dq_c(i, 0));
    }

    for (int i = 0; i < 7; ++i) {
        if (joint_vel_cmd_filtered_(i,0) >  max_dq) joint_vel_cmd_filtered_(i,0) =  max_dq;
        if (joint_vel_cmd_filtered_(i,0) < -max_dq) joint_vel_cmd_filtered_(i,0) = -max_dq;
        velocity_joint_handles_[i].setCommand(joint_vel_cmd_filtered_(i,0));
    }


    // 11. 动态参数缓变（你原来的逻辑）
    // cartesian_stiffness_ = cartesian_stiffness_target_;
    // cartesian_damping_   = cartesian_damping_target_;
    // std::cout << "=================== Controller update done. ===================" << std::endl;
}

// ==================== 目标位姿回调 ====================
void VariableCartesianAdmittanceJointVelController::equilibriumPoseCallback(
    const geometry_msgs::PoseStampedConstPtr& msg)
{
    // PoseStamped -> 4x4 齐次矩阵
    T_target       = Eigen::Matrix4d::Identity();
    T_target(0, 3) = msg->pose.position.x;
    T_target(1, 3) = msg->pose.position.y;
    T_target(2, 3) = msg->pose.position.z;

    Eigen::Quaterniond q(
        msg->pose.orientation.w, msg->pose.orientation.x, msg->pose.orientation.y, msg->pose.orientation.z);
    q.normalize();

    // 与当前 Tr 的四元数符号对齐，避免 180° 数值跳变
    Eigen::Matrix3d    R_current = tool_cal_imp.Tr.block<3, 3>(0, 0);
    Eigen::Quaterniond q_current(R_current);
    if (q_current.coeffs().dot(q.coeffs()) < 0.0) {
        q.coeffs() << -q.coeffs();
    }

    T_target.block<3, 3>(0, 0) = q.toRotationMatrix();

    // 把虚拟工具的平衡点设到目标位姿
    tool_cal_imp.init(T_target, Eigen::MatrixXd::Zero(4, 4));

    // 进入目标模式：update 里不再根据 delta_F 更新 Tr
    // goal_active_ = true;

    ROS_INFO_STREAM_THROTTLE(1.0,
                             "[VariableCartesianAdmittanceJointVelController] Received new equilibrium_pose goal.");

    std::cout << "++++++++++++++++ Target pose called " << std::endl;
}

// ==================== 其他回调 & 辅助函数 ====================
void VariableCartesianAdmittanceJointVelController::complianceParamCallback(
    serl_franka_controllers::compliance_paramConfig& config, uint32_t /*level*/)
{
    std::cout << " ++++++++++++++++ complianceParamCallback called. " << std::endl;
    // cartesian_stiffness_target_.setIdentity();
    // cartesian_stiffness_target_.topLeftCorner(3, 3)
    //     << config.translational_stiffness * Eigen::Matrix3d::Identity();
    // cartesian_stiffness_target_.bottomRightCorner(3, 3)
    //     << config.rotational_stiffness * Eigen::Matrix3d::Identity();

    // cartesian_damping_target_.setIdentity();
    // cartesian_damping_target_.topLeftCorner(3, 3)
    //     << config.translational_damping * Eigen::Matrix3d::Identity();
    // cartesian_damping_target_.bottomRightCorner(3, 3)
    //     << config.rotational_damping * Eigen::Matrix3d::Identity();
}

void VariableCartesianAdmittanceJointVelController::SpaceMouseDataCallback(
    const std_msgs::Float32MultiArray::ConstPtr& msg)
{
    int             rows = msg->layout.dim[0].size;
    int             cols = msg->layout.dim[1].size;
    Eigen::MatrixXd matrix(rows, cols);

    for (int i = 0; i < rows; ++i)
        for (int j = 0; j < cols; ++j)
            matrix(i, j) = msg->data[i * cols + j];
    space_mouse_data = matrix;
    std::cout << " +++++++++++++++++ >  SpaceMouse data in controller: " << space_mouse_data << std::endl;

    time_SpaceMouseDataCallback = 0;
    // std::cout << "++++++++++++++++ Space Mouse callback: " << std::endl;
    // publishTactileForceRawOnce();
}

void VariableCartesianAdmittanceJointVelController::TactileForceCallback(
    const std_msgs::Float32MultiArray::ConstPtr& msg)
{
    int             rows = msg->layout.dim[0].size;
    int             cols = msg->layout.dim[1].size;
    Eigen::MatrixXd matrix(rows, cols);

    for (int i = 0; i < rows; ++i)
        for (int j = 0; j < cols; ++j)
            matrix(i, j) = msg->data[i * cols + j];

    tactile_force_raw = matrix;

    //零点漂移标定
    if (!is_tactile_bias_initialized_) {
        if (tactile_bias_sample_count_ < TACTILE_BIAS_SAMPLES) {
            if (tactile_bias_sample_count_ == 0) {
                tactile_force_bias_sum_.setZero();
            }
            tactile_force_bias_sum_ += tactile_force_raw;
            tactile_bias_sample_count_++;
            return;   // 标定中，暂不更新 filtered 数据
        }
        else {
            
            tactile_force_0              = tactile_force_bias_sum_ / static_cast<double>(TACTILE_BIAS_SAMPLES);
            is_tactile_bias_initialized_ = true;
            ROS_INFO_STREAM("External Tactile Sensor Calibrated. Bias: " << tactile_force_0.transpose());
        }
    }

    // 扣除零偏

    Eigen::MatrixXd demean6 = tactile_force_raw - tactile_force_0;

    // 滤波
    for (int i = 0; i < 6; ++i) {
        tactile_force_filtered_(i, 0) = tactile_force_filters_[i].update(demean6(i));
    }


    // 平滑死区处理
    const double dead_zone = 0.3;

    for (int i = 0; i < 6; ++i) {
        double val = tactile_force_filtered_(i, 0);
        if (std::abs(val) < dead_zone) {
            val = 0.0;
        }
        else {
            // 减去死区值，保证连续性
            val -= (val > 0 ? dead_zone : -dead_zone);
        }
        tactile_force_filtered_(i, 0) = val;
    }


    z_force_filtered_ = tactile_force_filtered_(2, 0);

    tactile_force_ready_ = true;
}

void VariableCartesianAdmittanceJointVelController::publishZeroJacobian(const ros::Time& /*time*/)
{
    if (publisher_franka_jacobian_.trylock()) {
        for (size_t i = 0; i < jacobian_array.size(); i++) {
            publisher_franka_jacobian_.msg_.zero_jacobian[i] = jacobian_array[i];
        }
        publisher_franka_jacobian_.unlockAndPublish();
    }
}

VariableCartesianAdmittanceJointVelController::~VariableCartesianAdmittanceJointVelController()
{
    std::cout << "+++++++++++++ VariableCartesianAdmittanceJointVelController Destructor called. " << std::endl;
    // gripper->stop();
}


void VariableCartesianAdmittanceJointVelController::FinishPoseControllerDataCallback(
    const std_msgs::String::ConstPtr& msg)
{
    // 1. 直接访问字符串
    std::string data = msg->data;
    std::string key  = "start";   // 想要查找的子串
    ROS_INFO("-------------> Received finish_pose_controller_data_: %s", data.c_str());
    // 判断 data 里是否包含 key
    if (data.find(key) != std::string::npos) {
        goal_active_ = true;
        ROS_INFO(" ---- >strat pose control");
    }
    else {
        goal_active_ = false;
        ROS_INFO(" ---- >end pose control");
    }
}


void VariableCartesianAdmittanceJointVelController::publishTactileForceRawOnce()
{
    // if (!tactile_force_ready_) {
    //   return;
    // }

    std_msgs::Float32MultiArray msg;

    int rows = tactile_force.rows();
    int cols = tactile_force.cols();

    msg.layout.dim.resize(2);
    msg.layout.dim[0].label  = "rows";
    msg.layout.dim[0].size   = rows;
    msg.layout.dim[0].stride = rows * cols;

    msg.layout.dim[1].label  = "cols";
    msg.layout.dim[1].size   = cols;
    msg.layout.dim[1].stride = cols;

    msg.data.resize(rows * cols);
    for (int i = 0; i < rows; ++i) {
        for (int j = 0; j < cols; ++j) {
            msg.data[i * cols + j] = static_cast<float>(tactile_force(i, j));
        }
    }

    tactile_force_pub_.publish(msg);
    // std::cout << "++++++++++++++++ Published tactile_force_raw: "
    //           << tactile_force_raw << std::endl;
}

Eigen::Matrix<double, 7, 1> VariableCartesianAdmittanceJointVelController::computePoseCtrlDQ(
    const Eigen::Matrix4d& T, const Eigen::Matrix4d& Tr, double K_task_p, double K_task_v, double K_null,
    PoseCtrlExtras& ex)
{

    // 1) 误差（先算误差再做 gating）
    const Eigen::Matrix<double, 6, 1> delta_x = tool_cal_imp.T_to_se3(Tr * T.inverse());
    const double                      pos_err = delta_x.head<3>().norm();
    const double                      rot_err = delta_x.tail<3>().norm();

    // // 2) 迟滞 gating（避免阈值附近抖动）
    // if (ex.goal_active) {
    //     if (!ex.goal_reached) {
    //         if (pos_err < ex.pos_in && rot_err < ex.rot_in)_
    //             ex.goal_reached = true;
    //     }
    //     else {
    //         if (pos_err > ex.pos_out || rot_err > ex.rot_out)
    //             ex.goal_reached = false;
    //     }
    // }
    // else {
    //     ex.goal_reached = false;
    // }

    // 3) 到达后：直接 dq=0（任务项+零空间项都停）
    Eigen::Matrix<double, 7, 1> dq_cmd;
    dq_cmd.setZero();

    // if (ex.goal_active && ex.goal_reached) {
    //     dq_cmd.setZero();   // 返回 0 控制命令
    //     return dq_cmd;
    // }

    // 4) 未到达：控制律
    // 这里默认 xdot_ref = 0（典型“到点停”的姿态/位置控制写法）
    const Eigen::Matrix<double, 6, 1> e_dot = -(ex.xdot);

    Eigen::Matrix<double, 6, 1> v_cmd = K_task_p * delta_x;

    // 零空间项
    const Eigen::Matrix<double, 7, 7> I7 = Eigen::Matrix<double, 7, 7>::Identity();

    Eigen::MatrixXd J_inv = ex.J.completeOrthogonalDecomposition().pseudoInverse();


    const Eigen::Matrix<double, 7, 1> dq_null = K_null * (I7 - (J_inv) * (ex.J)) * ((ex.q_init) - (ex.q));

    // 合成
    dq_cmd = J_inv * v_cmd + dq_null;

    return dq_cmd;
}



void VariableCartesianAdmittanceJointVelController::spaceMouseTargetUpdate(
    const Eigen::MatrixXd& space_mouse_filtered_, Eigen::Matrix4d& T_target,
    const Eigen::Vector3d& k_v_xyz,   // 平移三个方向增益 (x,y,z)
    const Eigen::Vector3d& k_w_xyz,   // 旋转三个方向增益 (wx,wy,wz)
    double                 dt         // 时间步长
)
{
    // 读入 6D 输入：前3平移，后3旋转
    const Eigen::Vector3d v = space_mouse_filtered_.block<3, 1>(0, 0);
    const Eigen::Vector3d w = space_mouse_filtered_.block<3, 1>(3, 0);

    // ===== 平移：逐轴增益（Hadamard 逐元素乘）=====
    Eigen::Vector3d dp = (k_v_xyz.array() * v.array()).matrix() * dt;

    // ===== 旋转：逐轴增益（保持小角度）=====
    const Eigen::Vector3d dtheta = (k_w_xyz.array() * w.array()).matrix() * dt;

    if(z_force_filtered_ > 10.0){

        dp(2) = 0.0; // z方向不动

    }

    // dR = Exp([dtheta]^)：用 AngleAxis 近似实现小角度
    Eigen::Matrix3d dR    = Eigen::Matrix3d::Identity();
    const double    angle = dtheta.norm();
    if (angle > 1e-9) {
        dR = Eigen::AngleAxisd(angle, dtheta / angle).toRotationMatrix();
    }
    // 目标姿态更新（你原来是左乘：dR * R_target）
    Eigen::Matrix3d R_target = T_target.block<3, 3>(0, 0);
    R_target                 = dR * R_target;

    // 目标位置更新
    Eigen::Vector3d p_target = T_target.block<3, 1>(0, 3);
    p_target += dp;

    // 写回
    T_target.block<3, 3>(0, 0) = R_target;
    T_target.block<3, 1>(0, 3) = p_target;

    // 数值漂移修正：正交化（用四元数归一化）
    Eigen::Quaterniond quat(T_target.block<3, 3>(0, 0));
    quat.normalize();
    T_target.block<3, 3>(0, 0) = quat.toRotationMatrix();
}



bool VariableCartesianAdmittanceJointVelController::setCollisionBehavior(ros::NodeHandle& node_handle)
{


    ros::ServiceClient collision_client =
        node_handle.serviceClient<franka_msgs::SetFullCollisionBehavior>("/franka_control/set_full_collision_behavior");

    // 2. 等待服务上线 (超时 5秒)
    if (!collision_client.waitForExistence(ros::Duration(5.0))) {
        ROS_ERROR("VariableCartesianAdmittanceJointVelController: Failed to find collision service. Is franka_control "
                  "running?");
        // 这里可以选择 return false 终止初始化，也可以只打印 Error 继续运行(但不建议)
        return false;
    }

    franka_msgs::SetFullCollisionBehavior collision_srv;

    // 3. 准备参数：将所有阈值设为 100.0 (非常高，相当于禁用碰撞检测)
    // 注意：这非常危险！请确保手里拿着急停！
    Eigen::Matrix<double, 7, 1> torque_high;
    torque_high.setConstant(70.0);

    Eigen::Matrix<double, 6, 1> force_high;
    force_high.setConstant(70.0);


    // --- 设置 7维 关节力矩 ---
    Eigen::Map<Eigen::Matrix<double, 7, 1>>(collision_srv.request.lower_torque_thresholds_acceleration.data()) =
        torque_high;
    Eigen::Map<Eigen::Matrix<double, 7, 1>>(collision_srv.request.upper_torque_thresholds_acceleration.data()) =
        torque_high;
    Eigen::Map<Eigen::Matrix<double, 7, 1>>(collision_srv.request.lower_torque_thresholds_nominal.data()) = torque_high;
    Eigen::Map<Eigen::Matrix<double, 7, 1>>(collision_srv.request.upper_torque_thresholds_nominal.data()) = torque_high;

    // --- 设置 6维 笛卡尔力 ---
    Eigen::Map<Eigen::Matrix<double, 6, 1>>(collision_srv.request.lower_force_thresholds_acceleration.data()) =
        force_high;
    Eigen::Map<Eigen::Matrix<double, 6, 1>>(collision_srv.request.upper_force_thresholds_acceleration.data()) =
        force_high;
    Eigen::Map<Eigen::Matrix<double, 6, 1>>(collision_srv.request.lower_force_thresholds_nominal.data()) = force_high;
    Eigen::Map<Eigen::Matrix<double, 6, 1>>(collision_srv.request.upper_force_thresholds_nominal.data()) = force_high;

    // 4. 调用服务
    if (collision_client.call(collision_srv)) {
        if (collision_srv.response.success) {
            ROS_INFO("VariableCartesianAdmittanceJointVelController: >>> Collision behavior set to HIGH (100.0) <<<");
        }
        else {
            ROS_ERROR_STREAM(
                "VariableCartesianAdmittanceJointVelController: Robot refused to set collision behavior. Error: "
                << collision_srv.response.error);
            return false;
        }
    }
    else {
        ROS_ERROR("VariableCartesianAdmittanceJointVelController: Failed to call set_full_collision_behavior service.");
        return false;
    }
    return true;
}

std::pair<Eigen::Matrix<double, 6, 6>, Eigen::Matrix<double, 6, 6>>
VariableCartesianAdmittanceJointVelController::makeCartesianStiffnessDamping(const Eigen::Vector3d& k_trans,
                                                                             const Eigen::Vector3d& k_rot,
                                                                             const Eigen::Vector3d& d_trans,
                                                                             const Eigen::Vector3d& d_rot)
{
    Eigen::Matrix<double, 6, 6> K = Eigen::Matrix<double, 6, 6>::Zero();
    Eigen::Matrix<double, 6, 6> D = Eigen::Matrix<double, 6, 6>::Zero();

    // 平移 (x,y,z)
    K.topLeftCorner<3, 3>() = k_trans.asDiagonal();
    D.topLeftCorner<3, 3>() = d_trans.asDiagonal();

    // 旋转 (roll,pitch,yaw) 或 (wx,wy,wz) 对应的三个轴
    K.bottomRightCorner<3, 3>() = k_rot.asDiagonal();
    D.bottomRightCorner<3, 3>() = d_rot.asDiagonal();

    return {K, D};
}

void VariableCartesianAdmittanceJointVelController::update_eef_wrench(Eigen::Matrix<double, 6, 1>&      F_ext_corrected,
                                                                      const Eigen::Matrix<double, 6, 1> F_ext_raw)
{
    // 阶段 A: 启动时的零点标定 (前 50ms)
    // ======================================================
    if (!eef_wrench_bias_inited_) {
        // 累加当前力
        F_ext_bias_sum_ += F_ext_raw;
        eef_bias_sample_count_++;

        // 到了 50 次，计算平均值
        if (eef_bias_sample_count_ >= TARGET_BIAS_SAMPLES) {
            F_ext_bias_             = F_ext_bias_sum_ / static_cast<double>(TARGET_BIAS_SAMPLES);
            eef_wrench_bias_inited_ = true;

            // 打印一次结果
            ROS_INFO_STREAM("Force Bias Calibration Done. Bias: " << F_ext_bias_.transpose());
        }
    }

    // 1. 扣除零偏
    F_ext_corrected = F_ext_raw - F_ext_bias_;

    // 2. 死区处理 (Deadzone) - 即使扣除了Bias，噪声依然存在，必须加死区
    // 建议：力死区 2N, 力矩死区 0.5Nm
    double force_dead  = 0.5;
    double torque_dead = 0.5;

    for (int i = 0; i < 3; ++i) {
        if (std::abs(F_ext_corrected(i)) < force_dead)
            F_ext_corrected(i) = 0.0;
        else
            F_ext_corrected(i) -= (F_ext_corrected(i) > 0 ? force_dead : -force_dead);   // 连续过渡，防止跳变
    }
    for (int i = 3; i < 6; ++i) {
        if (std::abs(F_ext_corrected(i)) < torque_dead)
            F_ext_corrected(i) = 0.0;
        else
            F_ext_corrected(i) -= (F_ext_corrected(i) > 0 ? torque_dead : -torque_dead);
    }
}

}   // namespace serl_franka_controllers

PLUGINLIB_EXPORT_CLASS(serl_franka_controllers::VariableCartesianAdmittanceJointVelController,
                       controller_interface::ControllerBase)
