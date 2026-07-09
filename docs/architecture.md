# 架构总览

本文档说明当前真机仓库的包边界、消息流、节点关系和运行分层。仓库目标是把 Franka 真机控制链路拆成可排查的几层：硬件通信、负载配置、实时 torque controller、非实时 planner/runtime、传感器与可视化。

## 核心包

| 包 | 语言 | 部署层 | 核心职责 | 关键交互 |
| --- | --- | --- | --- | --- |
| `space_assembly_msgs` | msg | 接口层 | 定义控制、planner 和状态消息 | controller、planner、tools 共用 |
| `space_assembly_control` | C++ | 实时控制层 | `ros_control` torque controller、阻抗算法、力矩限幅 | 消费 `/space_assembly/control/trajectory` |
| `space_assembly_planner` | C++ | 规划与运行时层 | 常驻 planner、笛卡尔轨迹生成、runtime command 编排 | 消费 planner command，发布 trajectory |
| `space_assembly_data` | C++ | 数据层 | 接触判定、实验时序记录、轨迹跟踪误差记录 | 消费状态/轨迹/wrench，输出 CSV 和 contact state |
| `space_assembly_sensor` | C++ | 传感器层 | HPS74B raw 读取、FT sensor 采样、标定、补偿发布 | 发布 raw/contact wrench |
| `space_assembly_common` | C++ | 公共工具层 | 数学、李群、坐标变换、ROS 参数和 TCP frame 工具 | 被 control/planner/sensor 复用 |
| `space_assembly_tools` | C++ | 非实时工具层 | Franka load 设置、reset home 等工具节点 | 调 service 或 libfranka |
| `space_assembly_bringup` | launch/yaml | 集成层 | launch 入口与参数拼装 | 组合硬件、controller、planner、sensor |

## 主消息流

当前正式控制链路为：

```text
runtime command
  -> /space_assembly/planner/command
  -> space_assembly_planner
  -> /space_assembly/control/trajectory
  -> space_assembly_control
  -> franka_control realtime loop
  -> Franka FCI
```

`hold 当前 attachment 位姿` 和 `轨迹跟踪` 走同一条链路。区别只在 runtime 发出的 planner command：

- `run_hold_current_pose.sh`：发送 hold 当前 TCP 的 command。
- `run_trajectory_runtime.sh`：发送 `planner.yaml/default_command` 中配置的轨迹 command。

控制器只消费完整 trajectory，不关心 trajectory 来自 hold command 还是运动 command。

## 节点与话题简图

```text
[trajectory_runtime]
  -> /space_assembly/planner/command

[planner]
  <- /space_assembly/planner/command
  <- /franka_state_controller/franka_states
  -> /space_assembly/control/trajectory
  -> /space_assembly/planner/status

[space_assembly_controller]
  <- /space_assembly/control/trajectory
  <- /space_assembly/ft_sensor/contact_wrench   (可选)
  -> /space_assembly/control/status
  -> joint torque commands inside franka_control realtime loop

[ft_sensor_raw_publisher]
  -> /space_assembly/ft_sensor/raw

[ft_sensor_contact_wrench_publisher]
  <- /space_assembly/ft_sensor/raw
  <- /franka_state_controller/franka_states
  -> /space_assembly/ft_sensor/contact_wrench

[set_franka_load]
  -> /franka_control/set_load
  -> /franka_control/set_force_torque_collision_behavior

[reset_home]
  -> libfranka direct FCI connection
```

## FCI 通信约束

真机控制时只能有一个 FCI 客户端：

- `franka_control` 是正常控制链路唯一 FCI 客户端。
- 自研 torque controller 是 `ros_control` 插件，被加载到 `franka_control` 内部实时循环，不单独连接 FCI。
- planner、runtime、FT sensor、Foxglove 不连接 FCI。
- `reset_home` 是 libfranka 直连工具，必须在停止 `franka_control` 后运行。

## Launch 分层

### 三终端正式入口

| 入口 | 职责 |
| --- | --- |
| `hardware.launch` | 启动官方 `franka_control`，并自动设置 Franka 负载和碰撞阈值。 |
| `control_stack.launch` | 加载并启动 `space_assembly_controller`，同时启动常驻 planner。 |
| `trajectory_runtime.launch` | 等 controller/planner ready 后发送一次 planner command。 |

对应脚本：

```bash
tools/run_hardware.sh
tools/run_control_stack.sh
tools/run_hold_current_pose.sh
tools/run_trajectory_runtime.sh
```

需要排查时，通过 `hardware.launch set_franka_load:=false`、`control_stack.launch start_controller:=false` 或 `control_stack.launch start_planner:=false` 分别隔离硬件、controller 和 planner。

### 传感器入口

| 入口 | 职责 |
| --- | --- |
| `ft_sensor_raw_publisher.launch` | 读取 HPS74B 并发布 raw wrench。 |
| `ft_sensor_calibration.launch` | 单姿态检查、采样和求解。 |
| `ft_sensor_contact_wrench_publisher.launch` | 发布补偿后的 contact wrench。 |

### 工具入口

| 入口 | 职责 |
| --- | --- |
| `reset_home.launch` | 停止控制链路后回 Home。 |
| `foxglove.launch` | 启动 Foxglove Bridge。 |

## 配置分层

| 配置 | 职责 |
| --- | --- |
| `controller.yaml` | 实时 torque controller、阻抗增益、TCP 外参、力反馈和安全限幅。 |
| `planner.yaml` | planner topic、trajectory 参数、默认 command 和 runtime 等待参数。 |
| `franka_load.yaml` | Franka 负载质量、质心、惯量和 collision behavior。 |
| `ft_sensor_calibration.yaml` | HPS74B 读取、采样、标定、补偿和滤波参数。 |
| `reset_home.yaml` | reset home 的 IP、速度和目标关节角。 |

## 谁负责什么

如果现场运行失败，可以按下面的层次定位：

- FCI / Franka state 不通：`hardware.launch`、Franka Desk、网络和 FCI IP。
- 负载补偿异常或 torque mode 下沉：`franka_load.yaml`、`hardware.launch` 中的 `set_franka_load`。
- controller 没有 running：`control_stack.launch`、`controller_manager`、插件导出。
- planner 没有输出 trajectory：`control_stack.launch`、`planner.yaml`、`/space_assembly/planner/command`。
- 轨迹开始时间不对或卡顿：`trajectory_runtime.launch`、trajectory `header.stamp`、controller status。
- FT sensor 没有数据：串口权限、`ft_sensor_raw_publisher.launch`。
- contact wrench 不稳定：`ft_sensor_calibration.yaml`、标定结果、frame 和符号。

## 坐标系原则

业务 TCP 统一使用 `attachment`。

Franka 硬件直接提供 `O_T_EE`，仓库内部通过固定外参 `T_EE_attachment` 转到 `attachment`。控制器、planner 和 FT sensor 补偿应使用同一组：

```text
rotation_ee_tcp
position_ee_tcp
```

Franka load 的 `center_of_mass` 属于 Franka load/EE 坐标系，不是 `attachment` 坐标系。

## 控制层说明

`space_assembly_control` 当前由一个 ros_control 插件和若干算法对象组成：

- `Controller`：读取 Franka state/model，组装算法输入，做力矩限幅并下发。
- `ControllerRuntime`：管理 trajectory 缓存、采样、外力反馈、fallback 和 status 发布。
- `ClassicalImpedanceAlgorithm`：经典笛卡尔阻抗。
- `Se3ImpedanceAlgorithm`：李群阻抗实现。
- `franka_model`：整理 Franka model/state handle 提供的质量阵、科氏项、Jacobian 和状态量。

实时路径只使用 `franka_hw` / `franka_model` 提供的数据，不依赖 Pinocchio。

## Planner 分层

`space_assembly_planner` 当前保持轻量：

- `planner` 常驻等待 command。
- command 到达后读取当前 Franka state，转换到 `attachment`。
- 生成五次时间律 Cartesian trajectory。
- 发布 `space_assembly_msgs/ReferenceTrajectory` 到 `/space_assembly/control/trajectory`。
- `trajectory_runtime` 只负责编排：等待 controller/planner ready，然后发送一次 command。

后续 benchmark / experiment 可以在 planner command 层扩展，不需要让 controller 直接理解实验逻辑。
