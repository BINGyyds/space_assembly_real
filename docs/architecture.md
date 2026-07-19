# 架构总览

仓库按接口、公共库、实时控制、传感器、非实时运行时和系统集成划分。核心原则是：1 kHz 控制路径只保留确定性的模型、算法、轨迹采样和安全限幅，规划、记录、标定及硬件维护全部位于非实时进程。

## 依赖边界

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

- `space_assembly_common`：`geometry`、`robot_config`、`ros_utils`、`trajectory`。
- `space_assembly_control`：8 个实现单元，覆盖控制器入口、运行时、配置、安全、阻抗算法、Franka 模型、轨迹命令和硬件安全握手。
- `space_assembly_runtime`：轨迹、benchmark、记录与启动策略库，加非实时节点和 libfranka 独立维护工具。
- `space_assembly_sensor`：FT 采样/标定处理库，以及 raw/contact 两个 executable。
- `space_assembly_bringup`：5 个 YAML 和 7 个 launch。

`space_assembly_control` 不依赖 runtime。非实时 planner、CSV 记录和 libfranka 工具不能进入控制器依赖链。

## Benchmark 链路

```text
capture_benchmark_target
  <- /franka_state_controller/franka_states

benchmark_runner
  <- Franka state / contact wrench / controller status / planner status
  -> /space_assembly/planner/command
  <- /space_assembly/control/trajectory
  -> /space_assembly/benchmark/status
  -> /space_assembly/control/cancel

experiment_recorder
  <- /space_assembly/benchmark/status
  -> benchmark_summary.yaml + 时序 CSV
```

`capture_benchmark_target` 和 `benchmark_runner` 都是非实时 runtime 进程，只通过 ROS topic 读取状态或发送规划命令，不创建 `franka::Robot`，也不占用 FCI。trial 的唯一 FCI 客户端仍是 `franka_control`；runner 只在终态请求实时控制器取消当前轨迹。

当前 benchmark 同时依赖 planner、controller status 和 cancel。导纳已支持 planner 轨迹与 cancel，但尚未发布 benchmark 所需的 controller status，因此 benchmark 仍只接入阻抗控制器。

`benchmark.launch` 不组合 hardware、control 或 FT publisher。现场必须先独立启动这些链路，再启动一个 runner。`reset_home` 仍是 libfranka 直连维护工具，只能在停止 `franka_control` 后运行。

## 控制链路

```text
planner_command_sender
  -> /space_assembly/planner/command
  -> cartesian_planner
  -> /space_assembly/control/trajectory
  -> space_assembly_control/ImpedanceController
  -> franka_hw effort joint handles
  -> franka_control realtime loop
  -> Franka FCI
```

阻抗控制器每个周期依次完成：读取 Franka state/model、采样当前轨迹、构造阻抗输入、执行启动时选定的 classical 或 SE(3) 算法、施加绝对力矩与变化率限制、写入力矩命令、按低频门控发布状态。

控制周期沿用重构前的宽松策略，不参与 controller fault 判定。`period == 0` 时
Jacobian 差分和依赖时间推进的状态保持不变；大于 `5 ms` 或其他异常周期只累计到
`deadline_overrun_count`，用于定位实时调度问题。启动瞬间先下发 Coriolis 补偿，
随后由正常力矩绝对值和变化率限幅接管。

`robot_mode`、Franka error 和 `control_command_success_rate` 保留在状态消息中用于
诊断，不在 controller 内部构成自动 hard-fault gate。机器人 reflex/error 由
`franka_control/libfranka` 负责；仓库控制器只对无效模型、无效算法输出和力矩安全
失败执行自身 fault 处理。

控制实现按目录分层：

- `controllers/`：阻抗和导纳两个 ros_control 入口，负责硬件 handle、输入组装和命令下发。
- `algorithms/`：classical/SE(3) 阻抗和 decoupled/SE(3) 导纳。
- `configuration/`：启动期严格解析当前模式需要的配置。
- `safety/`：力矩限幅、控制状态决策和 live safety 身份匹配。
- `franka/`：把 Franka state/model 转成业务 TCP 数据；导纳路径只构造轻量运动学数据。
- `trajectory/`：非实时 mailbox、轨迹验证和实时采样。

## 控制器与柔顺轴

`control.launch` 先选择互斥控制模式，再选择模式内算法：

```bash
control_mode:=impedance impedance_algorithm:=classical|se3
control_mode:=admittance admittance_algorithm:=decoupled|se3
```

这些选项是启动期不可变配置。impedance 插件申领 `EffortJointInterface`，admittance 插件申领 `PositionJointInterface`；controller_manager 同一时刻只运行其中一个。

刚度、阻尼和轨迹期望前馈 wrench 的六维方向固定沿轨迹当前期望 `attachment` 坐标轴定义：

- classical 算法把这些量旋转到 base/world，再与 base/world 几何误差组合。
- SE(3) 算法把这些量旋转到当前 TCP body frame，再与 body error 组合。

该定义使轨迹接口只有一种明确语义，同时保留两种算法各自的数学误差坐标。当前 SE(3) 默认 K/D 沿用已使用的各向同性基线；若实验目标是观察方向柔顺差异，应先审核并配置各向异性增益。

## 坐标与轨迹语义

业务 TCP 为 `attachment`：

```text
T_O_attachment = T_O_EE * T_EE_attachment
```

controller、planner、FT 补偿和 recorder 都读取 `robot.yaml/tcp`。Franka `set_load` 的质心和惯量仍表达在 Franka `{E}` 坐标系中。

轨迹点中的 body twist 和 body acceleration 均表达在 TCP 坐标系；前馈 wrench 表达在该点的期望 TCP 坐标系。classical/SE(3) 力矩阻抗只使用轨迹前馈 wrench，不使用 FT 测量。位置导纳把轨迹作为时变 nominal，并组合为 `T_admitted = T_trajectory * T_compliance`；轨迹前馈 wrench 在导纳模式下忽略，柔顺偏移只由补偿后的 FT contact wrench 驱动。未收到轨迹时，启动或最近取消时锁存的 TCP 作为静态 nominal。

导纳实时链路使用轻量 kinematic data 和固定阻尼 DLS，不读取质量矩阵/Coriolis，也不每周期计算 SVD。wrench 超时后滤波值衰减到零，TCP 回到启动平衡点；周期异常或单周期求解失败仅保持上一条合法位置命令。虚拟状态和任务速度不再软件裁剪，关节参考仅保留合法位置范围，导数连续性交给 Franka `limit_rate`。

## 传感器链路

```text
HPS74B SDK
 -> /space_assembly/ft_sensor/raw
 -> 时间配对、标定补偿、连续时间低通滤波
 -> /space_assembly/ft_sensor/contact_wrench
 -> contact_detector / recorder / Foxglove
```

raw publisher 是唯一访问厂商 SDK 的进程。配对器使用源时间戳和 steady receipt watermark，拒绝重复、回退和超过 50 ms 的样本；源 epoch 变化时重置滤波状态。标定加载采用 fail-closed：未批准、身份不匹配或质量超限时不发布补偿 wrench。

## 硬件安全

正常控制时 `franka_control` 是唯一 FCI 客户端。`set_franka_load` 在启动阶段：

1. 严格读取并校验 `robot.yaml/franka_load`。
2. 只调用 Franka load 服务，不调用 `set_full_collision_behavior`。
3. load 成功后发布包含机器人身份的 ready 状态。

Controller 初始化时必须观察到相同机器人身份和 `ready=true`，否则拒绝加载。Franka 当前原生 collision/reflex 设置保持不变。`reset_home` 和 FT 关节姿态标定会直连 libfranka，只能在 `franka_control` 停止后运行。

运行期采用“限幅持续生效、超限只做诊断”的实验策略：跟踪误差越界和持续力矩饱和
分别写入 `ControllerStatus`，但不会自动清除轨迹。`FaultHold` 可由下一条合法轨迹
恢复；只有模型或力矩命令出现非有限值、力矩安全内部状态失效等 `HardFault` 才会请求
外部 watchdog 通过 `controller_manager` 停止插件。Franka 官方 collision/reflex 保护
不受该策略影响。

## 配置与启动入口

配置固定加载到：

```text
/space_assembly/config/robot
/space_assembly/config/safety
/space_assembly/config/control
/space_assembly/config/experiment
/space_assembly/config/maintenance
/space_assembly/sensor_config/robot
/space_assembly/sensor_config/experiment
/space_assembly/sensor_config/maintenance
/space_assembly/command_config/experiment
/space_assembly/benchmark_config/robot
/space_assembly/benchmark_config/experiment
/space_assembly/recording_config/robot
/space_assembly/recording_config/experiment
```

| Launch | 职责 |
| --- | --- |
| `hardware.launch` | 唯一加载 robot/safety；启动 `franka_control`、设置 load 并发布硬件就绪状态 |
| `control.launch` | 唯一加载 control/experiment；选择 controller/frame 并启动控制器和 planner |
| `command.launch` | 加载 command 专用 experiment 快照，等待 controller/planner 后发送命令 |
| `sensor.launch` | 加载 sensor 专用快照；raw 独立，contact 只依赖 Franka state，solve 可离线运行 |
| `experiment.launch` | 加载 recorder 专用 robot/experiment 只读快照并等待数据 |
| `maintenance.launch` | hardware 停止后独占加载 robot/maintenance，执行回位或关节姿态标定 |
| `benchmark.launch` | 加载 benchmark 专用 robot/experiment 快照，执行目标采集或单次 trial 与记录 |

hardware/control 的正式全局配置根各有唯一 owner，并在启动时先清空再加载。sensor、command、benchmark 和 recorder 则在独立命名空间加载同一 YAML 的只读快照，避免其启动结果依赖其他 launch 的先后顺序或 ROS 参数残留。配置快照只消除参数耦合，不消除真实数据依赖：contact 仍需 Franka state，command 仍需 controller/planner，benchmark trial 仍需 hardware/control/contact。修改配置后应重启使用该配置的对应进程；维护 launch 与 hardware 会话禁止并行。
