# 架构总览

本仓库将真机链路划分为接口、公共工具、实时控制、传感器、非实时运行时和系统集成六层。原则是：1 kHz 控制路径保持短小，规划、记录、可视化和 libfranka 工具不进入实时插件。

## Package Boundary

| Package | 部署属性 | 核心职责 |
| --- | --- | --- |
| `space_assembly_msgs` | 接口 | 类型化规划命令、TCP 轨迹、控制/规划/接触/诊断消息 |
| `space_assembly_common` | 通用库 | 李群、数学、frame 转换、配置来源解析、统一 trajectory sampler |
| `space_assembly_control` | 实时 | `ros_control` 插件、Franka model 数据整理、阻抗算法、力矩限幅 |
| `space_assembly_sensor` | 传感器 | HPS74B raw 驱动、FT 静态标定、重力补偿和 contact wrench |
| `space_assembly_runtime` | 非实时 | Cartesian planner、command sender、recorders、reset/load/标定工具 |
| `space_assembly_bringup` | 集成 | YAML、launch、节点组合和真机参数 |

依赖方向：

```text
space_assembly_msgs
        ↓
space_assembly_common
   ├── space_assembly_control
   ├── space_assembly_sensor
   └── space_assembly_runtime
              ↓
     space_assembly_bringup
```

`space_assembly_control` 不依赖 runtime；非实时 planner、CSV 和 libfranka 工具无法进入 1 kHz 插件依赖链。

## Control Data Flow

```text
send_trajectory_command.sh
  -> planner_command_sender
  -> /space_assembly/planner/command
  -> cartesian_planner
  -> /space_assembly/control/trajectory
  -> space_assembly_control/Controller
  -> franka_hw effort joint handles
  -> franka_control realtime loop
  -> Franka FCI
```

Hold 与运动轨迹共用该链路。`send_hold_command.sh` 发送类型化 hold command；`send_trajectory_command.sh` 发送 profile 或动态目标。

## FCI Ownership

- 正常控制中，`franka_control` 是唯一 FCI 客户端。
- 自研 controller 是由 `controller_manager` 加载到 `franka_control` 实时循环的插件，不创建第二条机器人连接。
- planner、recorder、FT publisher 和 Foxglove 只使用 ROS topic/service。
- `reset_home`、`ft_sensor_joint_pose_calibrator` 是 libfranka 直连工具，只能在 `franka_control` 停止后独立运行。

## Controller

`space_assembly_control` 主链路：

```text
读取 Franka state/model
-> ControllerRuntime 选择并采样 trajectory
-> desired.feedforward_wrench_desired_tool（仅 trajectory 命令）
-> ComplianceFrameAdapter 旋转 K/D 和 desired-tool wrench
-> 启动期选中的唯一 classical 或 SE(3) algorithm.update()
-> 绝对力矩与单周期变化率限幅
-> setCommand()
-> 低频 status/diagnostics
```

职责：

- `Controller`：硬件 handle、算法输入/输出、trajectory 前馈映射、力矩安全和下发。
- `ControllerRuntime`：trajectory/cancel ROS 回调、命令 mailbox、统一轨迹采样、reference 生命周期和状态发布；不订阅 measured/contact wrench。
- `ControllerProfile/AlgorithmFactory`：只在 `Controller::init()` 读取绝对
  canonical/advanced namespace，并构造一个算法；失败时不回退到 classical。
- `ComplianceFrameAdapter`：把 profile K/D 从 `base|tool` 柔顺轴转换到
  算法 native frame；tool 轴跟随期望 TCP 姿态。
- `ClassicalImpedanceAlgorithm`：base/world 几何误差与几何 twist。
- `Se3ImpedanceAlgorithm`：attachment body frame 下的李群误差动力学。
- `franka_model`：把 `O_T_EE` 模型数据转换到 attachment TCP。

诊断 topic `/space_assembly/control/diagnostics` 默认关闭；启用后发布期望/实际 body twist、任务/零空间/Coriolis 力矩、限幅前后力矩和 `Jdot*qdot`。

controller strategy 和 compliance frame 只在启动期选择：

```bash
tools/start_control_stack.sh controller_profile:=classical_default control_frame:=base
tools/start_control_stack.sh controller_profile:=se3_default control_frame:=tool
```

空 `control_frame` 使用 profile 默认并清除同一参数服务器上一次显式 override。
运行路径没有第二个 plugin、type/frame switch、参数读取或字符串构造。
status/diagnostics 中的 `compliance_frame` 只表示 K/D 柔顺轴；`error_frame`
独立表示算法 native task-error frame（classical 为 base，SE(3) 为 current TCP）。

## Trajectory Semantics

`ReferenceTrajectoryPoint` 正式字段为：

```text
time_from_start
pose
body_twist
body_acceleration
optional feedforward wrench (`has_wrench`/`wrench`)
```

其中 body twist 是 TCP 原点的几何速度表达在 TCP 中：

```text
v_body = R^T v_world
w_body = R^T w_world
```

它不是完整 SE(3) Adjoint 转换的 spatial screw twist，不包含 `p x omega`。

trajectory `header.stamp` 为发布时间加 `0.1 s`。stamp 前 controller 保持首点；轨迹内按 `time_from_start` 线性/几何插值；结束后根据 `hold_last_point` 保持末点或超时退出。

trajectory wrench 是 `[force, torque]`，表达在期望 TCP 轴、取矩于当前实际 TCP 控制点，并以 `+J^T F` 的执行器符号作为前馈命令。采样后的状态字段为 `feedforward_wrench_desired_tool`。它不是 FT 传感器测得的 contact wrench。

## Planner Profiles

`planner.yaml/profiles` 提供：

- `single_cartesian`：当前 attachment 到单个相对/绝对目标。
- `multi_cartesian`：当前 attachment 经多个 waypoint 分段运动。
- `circle_xy`：当前 attachment 为圆心，approach、圆周和 return。
- `spiral_exploration`：approach、两阶段螺旋探索和 return。

`CartesianTrajectoryBuilder` 只分发模式；各 primitive 独立实现。位置和 SO(3) 姿态使用五次时间律，首点必须等于命令触发时的当前 attachment。

## Sensor and Data

```text
HPS74B SDK
 -> /space_assembly/ft_sensor/raw
 -> FT bias/load/gravity compensation
 -> /space_assembly/ft_sensor/contact_wrench
 -> Foxglove / contact_detector / experiment_recorder
```

contact wrench 链路与实时 torque 控制隔离：`ControllerRuntime` 不订阅该 topic，measured wrench 不进入阻抗算法或 torque 方程。显式请求 legacy `external_wrench_feedback:=true` 会 fail closed 并拒绝控制器启动；控制器的 wrench 前馈只来自 trajectory 命令。

数据节点位于 runtime：

- `trajectory_tracking_recorder`：输出 desired、actual、tracking error 三份同格式 CSV。
- `experiment_recorder`：输出精简 robot timeseries、contact boundary points 和 metadata。
- `contact_detector`：force norm 双阈值和持续时间判定。

recorders 与 controller 使用同一个 `ReferenceTrajectorySampler`，避免期望轨迹时间轴不一致。

## Frames

业务 TCP 固定为 `attachment`：

```text
T_O_attachment = T_O_EE * T_EE_attachment
```

controller、planner、FT 补偿和 recorder 必须加载一致的 `rotation_ee_tcp`、`position_ee_tcp`。Franka `set_load` 的质心仍按 Franka load/EE frame 定义，不按 attachment 定义。

## Bringup

| Launch | 职责 |
| --- | --- |
| `hardware.launch` | 启动 `franka_control`，强制应用 robot load 与已审批 collision arrays，并提供 live safety status |
| `control_stack.launch` | 选择启动期 controller/frame/collision/trajectory profiles；打印 resolved config，live safety identity 匹配后启动 torque controller 和常驻 Cartesian planner |
| `planner_command.launch` | 等待 controller/planner 后发送一次命令 |
| `experiment_recording.launch` | 接触检测与实验 CSV 记录 |
| `trajectory_tracking_recording.launch` | 期望/实际/误差轨迹记录 |
| `ft_sensor_*.launch` | raw、标定和补偿链路 |
| `reset_home.launch` | 独立 libfranka 回位工具 |

常规流程：

```bash
tools/start_hardware.sh
tools/start_control_stack.sh
tools/send_hold_command.sh
# 或 tools/send_trajectory_command.sh trajectory_profile:=benchmark
```

普通启动只加载 `/space_assembly/profiles/...` 下的 canonical profile 和
`/space_assembly/overrides/...` 下的显式 scalar。旧文件路径参数默认为空；只有
显式迁移时才加载到 `/space_assembly/legacy/<consumer>/...`，不会覆盖 canonical
参数树。launch 会在每次启动前清空它拥有的 legacy/override/private 参数树，避免
ROS master 中残留的条件参数跨实验继续生效。
