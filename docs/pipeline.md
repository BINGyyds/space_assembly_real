# Pipeline 规划

本仓库当前处于 SE(3) 笛卡尔阻抗控制基础能力验证阶段。命名上区分三类入口：

```text
se3_cartesian_impedance_control  当前 trajectory 发布示例
benchmark                        后续正式 benchmark
experiment                       后续完整实验
```

## 当前阶段

当前可运行的主链路是：

```text
hardware.launch
  -> franka_control.launch

se3_torque_controller.launch
  -> hardware.launch
  -> controller.yaml
  -> controller_manager/spawner

se3_cartesian_impedance_control.launch
  -> se3_torque_controller.launch
  -> se3_cartesian_impedance_control 节点
  -> /space_assembly/control/trajectory

se3_trajectory_tracking.launch
  -> se3_torque_controller.launch
  -> se3_trajectory_reference_publisher 节点
  -> /space_assembly/control/trajectory

planning_stack.launch
  -> se3_planner 节点
  -> 订阅 /space_assembly/planner/command
  -> /space_assembly/control/trajectory

se3_two_stage_tracking.launch
  -> se3_torque_controller.launch
  -> se3_planner 节点
  -> 默认自动生成 planner command
  -> /space_assembly/control/trajectory

ft_sensor_calibration.launch
  -> ft_sensor_calibrator 节点
  -> /space_assembly/ft_sensor/raw
  -> /franka_state_controller/franka_states
  -> 标定质量、质心和 wrench 零偏

ft_sensor_contact_wrench_publisher.launch
  -> ft_sensor_raw_publisher.launch（默认启动）
  -> ft_sensor_contact_wrench_publisher 节点
  -> /space_assembly/ft_sensor/contact_wrench
```

`se3_cartesian_impedance_control` 的作用是读取第一帧 `/franka_state_controller/franka_states`，将 `O_T_EE` 转换为 `attachment` TCP，固定当前 TCP 位姿为目标位姿，并一次性发布 hold trajectory。节点保持 latched publisher 存活，供 controller 接收整段轨迹。

`se3_trajectory_tracking` 的作用是读取当前 `attachment` TCP 位姿，根据 `relative_delta_body` 生成一段五次时间律 SE(3) 轨迹，离散成 `ReferenceTrajectory` 点数组后一次性发布。controller 在 1 kHz 实时循环内按时间采样轨迹，轨迹结束后由 `hold_last_point` 保持终点。

`se3_two_stage_tracking` 的作用是启动常驻 `se3_planner`，由 planner command 触发两段式轨迹生成。当前默认命令为相对当前 TCP 的小位姿增量，planner 会先构造 approach pose，再构造 final/docking pose，并输出同一个 `ReferenceTrajectory` 接口。

末端六维力传感器当前只作为非实时观测和后续 benchmark 的准备链路。标定与补偿节点不放在 1 kHz 控制器里，补偿后的 contact wrench 先用于 Foxglove、日志和方向验证。raw wrench 保持原始数据，contact wrench 默认做一阶低通滤波。

## 后续阶段

后续流程按下面顺序扩展：

```text
benchmark
  -> 在已验证的通用 torque controller 上增加标准测试流程
  -> 记录误差、力矩、外力、接触状态和执行结果

experiment
  -> 组合 benchmark、日志、可视化和任务编排
  -> 对应完整真机实验流程
```

如果后续 benchmark 需要多 waypoint 轨迹，并要求速度、加速度或力矩约束下的时间参数化，再单独评估是否引入 TOPPRA。当前 hold 示例不需要 TOPPRA。

## 运行入口

以下脚本只在工控机现场终端或工控机容器中使用，用于连接 FCI、启动 controller 或打开现场可视化入口：

```bash
tools/run_hardware.sh
tools/run_joint_space_torque_hold.sh
tools/run_se3_cartesian_impedance_control.sh
tools/run_se3_trajectory_tracking.sh
tools/run_se3_two_stage_tracking.sh
tools/run_ft_sensor_collect_sample.sh
tools/run_ft_sensor_solve_calibration.sh
tools/run_ft_sensor_contact_wrench_publisher.sh
tools/run_foxglove.sh
```

这些脚本只负责加载 ROS/catkin 环境并转发到对应 launch。

个人电脑通过 Remote SSH / Dev Container 只负责编辑代码、构建镜像、编译工作区和查看容器内源码，不作为 Franka 运行脚本入口。
