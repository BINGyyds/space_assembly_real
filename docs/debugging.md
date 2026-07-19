# 调试与排障

真机调试按硬件通信、官方控制链、配置、安全握手、自定义控制器、轨迹和传感器的顺序进行。以下命令应在工控机现场终端或工控机容器中执行。

## 1. FCI 与 franka_control

先确认 libfranka 通信：

```bash
echo_robot_state "$ROBOT_IP"
print_joint_poses "$ROBOT_IP"
```

再启动仓库硬件入口：

```bash
tools/start_hardware.sh
```

检查状态和控制器管理服务：

```bash
rostopic echo -n1 /franka_state_controller/franka_states
rosservice call /controller_manager/list_controllers
rosservice call /space_assembly/hardware/safety_status "{}"
```

若 hardware-ready service 不存在或 `ready=false`，检查：

- `/space_assembly/config/robot/franka_load` 是否为合法刚体参数。
- Franka load service 是否返回成功。
- 返回的 `robot_profile_id` 是否与 `robot.yaml/profile_name` 一致。

该节点不再调用 `set_full_collision_behavior`，Franka 原生 collision/reflex 设置保持不变。不要绕过 load-ready 握手直接加载控制器。

## 2. 固定配置根

确认本次启动实际加载的配置：

```bash
rosparam get /space_assembly/config/robot
rosparam get /space_assembly/config/safety
rosparam get /space_assembly/config/control
rosparam get /space_assembly/config/experiment
rosparam get /space_assembly/config/maintenance
rosparam get /space_assembly/sensor_config
rosparam get /space_assembly/command_config
rosparam get /space_assembly/benchmark_config
rosparam get /space_assembly/recording_config
```

仓库没有 legacy 或 override 配置树。hardware 负责全局 robot/safety，control 负责全局 control/experiment；sensor、command、benchmark 和 recorder 使用各自的只读快照。若参数与 YAML 不一致，应重启对应入口，不要在会话运行中手工 `rosparam load`。ROS 参数会在 launch 退出后继续保留，因此不能用“参数还存在”判断某个进程仍在运行。

`robot.yaml` 的负载或机器人身份变化时必须重启完整 hardware + control 会话。`safety.yaml` 只被保留的阻抗软件限幅和诊断读取，不再被 hardware 入口下发到 Franka。

### 启动依赖矩阵

各入口现在会自行加载所需 YAML；下表只列真实的 topic、service、FCI 和设备依赖：

| 入口 | 必须先运行 | 不能同时运行或重复启动 |
| --- | --- | --- |
| `start_hardware.sh` | ROS master、机器人网络可用 | `reset_home.sh`、`calibrate_ft_joint_poses.sh` 或其他 FCI 客户端 |
| `start_control_stack.sh` | hardware 且 load ready | 第二个 control stack；admittance 还需 contact wrench |
| `send_hold_command.sh` / `send_trajectory_command.sh` | hardware + control stack | planner 将轨迹发给阻抗或导纳 controller |
| `start_ft_raw_publisher.sh` | USB 串口可用 | contact publisher 或另一个 raw publisher |
| `start_ft_contact_publisher.sh` | hardware（提供 Franka state） | 单独 raw publisher；本入口已经包含 raw |
| `record_trajectory_tracking.sh` / `record_experiment.sh` | 无，可提前等待 topic | benchmark trial 已经包含 experiment recorder，不能重复记录同一 run |
| `capture_benchmark_target.sh` | hardware、机器人稳定在完全对接位姿 | 无，不连接 FCI |
| `run_benchmark_trial.sh` | hardware + control stack + contact publisher | 单独 `record_experiment.sh`；trial 已包含 detector/recorder |
| `reset_home.sh` | `franka_control` 已停止、FCI 空闲 | hardware/control/其他 FCI 客户端；独立 FT raw 可继续运行 |
| `calibrate_ft_joint_poses.sh` | `franka_control` 已停止、FCI 空闲 | hardware/control/单独 raw；本入口已经包含 raw |

如果某个入口仍表现为“先启动另一个无关脚本才可用”，先查看该节点的
`~robot_config_root`、`~experiment_config_root` 或 `~maintenance_config_root`，确认它指向
对应的 `sensor_config`、`command_config`、`benchmark_config` 或 `recording_config` 快照，
再检查真正缺失的 topic/service。不要用手工 `rosparam load` 掩盖问题。

## 3. 控制器与柔顺轴

按“控制模式 -> 具体算法”分别验证：

```bash
tools/start_control_stack.sh control_mode:=impedance impedance_algorithm:=classical
tools/start_control_stack.sh control_mode:=impedance impedance_algorithm:=se3
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=decoupled
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=se3
```

检查控制器：

```bash
rosservice call /controller_manager/list_controllers
```

阻抗模式可继续检查 `/space_assembly/control/status`；最小导纳模式不发布该 topic。
参数写错时 launch 会立即拒绝。`control_mode` 决定 Effort/Position 接口插件，算法参数只在启动时解析；切换时必须停止并重新加载 controller，不存在运行时切换 service。

控制器加载失败时依次检查：

1. 插件是否可见：`rospack plugins --attrib=plugin controller_interface | grep space_assembly_control`。
2. `robot.yaml` 的 joint、TCP 和 robot identity 是否完整。
3. `control.yaml` 的 schema、当前模式和当前算法分支是否通过严格校验。
4. `safety.yaml` 软件限幅是否等于或严于编译期上限。
5. hardware-ready 返回的机器人身份是否与本次 `robot.yaml` 一致。

## 4. 轨迹链路

先发送保持命令：

```bash
tools/send_hold_command.sh
```

再发送 `experiment.yaml/trajectory/profiles` 中的命名轨迹：

```bash
tools/send_trajectory_command.sh trajectory:=single_test
tools/send_trajectory_command.sh trajectory:=benchmark
```

导纳首次轨迹验证使用无接触、小幅慢速 profile：

```bash
tools/record_trajectory_tracking.sh run_id:=admittance_tracking
tools/send_trajectory_command.sh trajectory:=admittance_tracking \
  run_id:=admittance_tracking
```

逐段检查：

```bash
rostopic echo -n1 /space_assembly/planner/command
rostopic echo -n1 /space_assembly/planner/status
rostopic echo -n1 /space_assembly/control/trajectory
rostopic echo -n1 /space_assembly/control/status
```

若阻抗模式下 `active_reference=false`，检查命令是否到达、轨迹 stamp 是否过旧、点时间是否严格递增以及轨迹误差是否超过 `safety.yaml/trajectory_error_limits`。导纳当前不发布 `ControllerStatus`，以 controller 的 `received trajectory` 日志、轨迹 recorder 和实际运动为准。

控制器状态中：

- `controller_type` 表示当前加载的是 classical 还是 SE(3) 算法。
- `feedforward_wrench_desired_tcp` 是沿当前期望 TCP 轴表达的轨迹前馈，不是 FT 测量值。
- `torque_rate_saturated` 或持续限幅说明期望运动、增益或模型需要重新检查。
- `tracking_error_limit_exceeded=true` 表示平移或姿态误差超过 `safety.yaml`
  中的告警阈值；`position_tracking_error_norm` 和
  `orientation_tracking_error_norm` 给出对应范数。该告警不会清除轨迹或停止控制器。
- 持续力矩限幅只累计 `absolute_saturation_duration` 和
  `rate_saturation_duration`，不会自动切换到 `FaultHold`。实验人员根据曲线和机械臂
  状态决定是否手动停止。

### 4.1 轨迹振荡 A/B 排查

`control.yaml/filters/jacobian_dot_cutoff_hz` 控制 Jacobian 数值微分的低通截止
频率。默认 `10.0 Hz`；设为 `0.0` 时只禁用 `Jdot*qdot` 补偿，不会关闭期望
加速度、Coriolis、任务反馈或零空间控制。修改后必须停止并重新启动 control stack。

先保持默认值运行一条小幅、低速、单轴轨迹，并同时观察：

```bash
rostopic echo /space_assembly/control/diagnostics
rostopic echo /space_assembly/control/status
```

再只把 `jacobian_dot_cutoff_hz` 改为 `0.0`，用相同初始位姿、轨迹、负载和
阻抗增益重复实验。按以下证据定位：

- 抖动时 `jacobian_dot_q_dot` 与 `task_torque` 同步出现尖峰，关闭后明显消失：
  数值微分项是主要嫌疑，应继续降低截止频率或改用模型解析项。
- `pre_limit_torque` 平滑但 `commanded_torque` 与其持续不一致，同时
  `torque_rate_saturated=true`：主要问题是力矩变化率限幅或期望轨迹过激。
- `deadline_overrun_count` 增长、`control_period` 异常或
  `command_success_rate` 下降：先处理实时循环，不调整阻抗增益。
- `Jdot*qdot` 平滑、没有限幅和实时告警，但误差呈低频周期振荡：优先检查
  任务方向的有效操作空间惯量与阻尼比；传统阻抗的固定 `K/D` 不保证所有
  位姿都处于临界阻尼。

一次实验只改变一个参数。关闭 `Jdot*qdot` 是诊断手段；若关闭后只是误差变大
而振荡不变，不应将其作为最终配置。

控制周期沿用重构前策略，不再触发 `FAULT_INVALID_PERIOD`。`period == 0` 时不做
Jacobian 差分或时间累计；超过 `5 ms` 等异常只增加 `deadline_overrun_count`。
启动阶段偶发增长可以记录观察，运行过程中持续增长仍说明实时调度或系统负载有
问题，但不会由 controller 主动停机。

阻抗控制器中的 `command_success_rate`、robot mode 和 Franka error 当前只用于状态诊断，不再由
它自动转换成 `FAULT_ROBOT_ERROR` 或 `FAULT_LOW_COMMAND_SUCCESS_RATE`。最小导纳控制器同样不再根据 robot mode 或跟踪误差额外冻结参考；Franka 硬件仍会对真实错误执行 reflex。
若 Franka 发生真实 reflex/error，应从 `franka_control` 日志和 Franka state 排查。

位置导纳出现 `communication_constraints_violation` 时，先保持 hardware 会话运行，停止
完整 control stack，然后运行：

```bash
tools/start_minimal_joint_position_hold.sh
```

不要再发送 `send_hold_command.sh`。该模式只重复启动时的 `q_d`；若仍失败，算法、IK、
轨迹和 ROS 状态发布已经排除，应检查 Release 编译、PREEMPT_RT、实时线程权限、CPU
调频和 FCI 网卡。若该模式稳定，先用 `admittance_algorithm:=decoupled` 且 `select`
全零确认固定平衡点与 IK 空载链路，再只开放 attachment Z 轴。解耦式单轴稳定后才切
`admittance_algorithm:=se3`。

`FaultHold` 仍用于阻抗算法计算失败等可降级故障，但不再永久锁死：下一条通过完整
校验和起点连续性检查的轨迹会重置阻抗算法并恢复 tracking。模型数据或最终力矩命令
出现 NaN/Inf 等 `HardFault` 仍会请求 watchdog 停止 controller。

## 5. Benchmark

当前 benchmark 依赖 planner、controller status 和 cancel，只支持阻抗控制模式；不要在最小导纳模式下启动 trial。

先确认正式 trial 的依赖都已启动：

```bash
rostopic hz /franka_state_controller/franka_states
rostopic hz /space_assembly/ft_sensor/contact_wrench
rostopic echo -n1 /space_assembly/control/status
rostopic echo -n1 /space_assembly/planner/status
```

运行 trial 时单独观察状态：

```bash
rostopic echo /space_assembly/benchmark/status
```

常见拒绝或失败原因：

- runner 启动即报 `benchmark.true_target.approved must be true`：尚未完成人工示教目标确认。运行 `tools/capture_benchmark_target.sh`，把输出写入 `experiment.yaml/benchmark/true_target`，核对后再将 `approved` 改为 `true`。
- `home_mismatch`：当前 7 个关节角与 `robot.yaml/home_joint_position` 的任一轴偏差超过 `home_check/joint_tolerance`。停止 control 和 hardware，使用 `tools/reset_home.sh` 回位，再重启完整链路。
- `wrench_timeout`：预检阶段没有及时收到补偿 wrench；`wrench_unavailable`：轨迹执行中 wrench 断流或超时。检查 contact publisher、标定批准状态和 topic 频率。
- `planner_unavailable`：planner status 不新鲜、planner 未处于 `idle/ready`，或 planner command 没有订阅者；`planner_rejected`：当前 `trial_id` 的 planner status 进入 `error`。检查 planner 日志和 `/space_assembly/planner/status`。
- `controller_unavailable` 或 `controller_fault`：controller status/cancel 接口不存在、状态超时或控制器进入 hard fault/stop requested。先停止 trial，再排查控制器和 Franka 状态。
- `state_timeout` 或 `state_unavailable`：Franka state 缺失、过期、包含非有限值，或机器人进入 reflex/user stopped/error 状态。
- `force_limit_exceeded`：补偿后力范数超过 `30 N` 软件中止阈值。runner 已请求 `/space_assembly/control/cancel`；先解除接触并排查目标、偏置和 FT 补偿，不要立即重发 trial。
- `stability_timeout`：轨迹结束后 5 s 内未连续满足 `1 mm + 15 N + 2 s`。

受控人工中止使用：

```bash
rostopic pub -1 /space_assembly/benchmark/cancel std_msgs/Empty "{}"
```

runner 会先请求 controller cancel，再发布 `manual_abort` 终态并退出。第一次 `Ctrl+C` 具有相同语义。不要通过主动撞击验证 30 N；该阈值只是非实时软件保护，Franka collision/reflex 才是硬件保护。

每次 trial 结束后如需回 home，先停止 benchmark、control 和 hardware。`tools/reset_home.sh` 直连 libfranka；若 `franka_control` 仍占用 FCI，它会连接失败。benchmark runner、目标采集和 recorder 本身都不连接 FCI。

## 6. FT 传感器

raw publisher 可在未启动 hardware/control 时独立运行。contact publisher 会同时启动 raw，并需要 hardware 提供 Franka state，但不需要 torque controller 或 planner；不要同时运行两个 FT publisher 脚本。

检查原始数据：

```bash
tools/start_ft_raw_publisher.sh
rostopic echo -n1 /space_assembly/ft_sensor/raw
rostopic hz /space_assembly/ft_sensor/raw
```

检查补偿数据：

```bash
tools/start_ft_contact_publisher.sh
rostopic echo -n1 /space_assembly/ft_sensor/contact_wrench
```

补偿节点拒绝启动时，重点检查 `robot.yaml/ft_compensation_calibration`：必须同时满足 `valid`、`approved`、传感器身份、版本、有限值、RMSE、条件数和样本数约束。不能把历史未验证结果直接改成 `approved: true`；应重新采集并人工审核。

配对或输出频率异常时检查：

- raw 与 Franka state 的源时间戳是否单调。
- 两条 topic 的接收间隔是否小于 50 ms freshness 窗口。
- 传感器进程重启后是否产生重复或回退时间戳。
- `experiment.yaml/ft_contact/filter_cutoff_hz` 是否为有限正数。

## 7. 记录与回位

```bash
tools/record_trajectory_tracking.sh run_id:=tracking_001
tools/record_experiment.sh run_id:=experiment_001
```

两个 recorder 入口都可先于 hardware/control 启动。`experiment.launch` 会加载
recorder 专用的 robot/experiment 只读配置快照，节点随后等待 trajectory、Franka
state 和 wrench topic；后续启动 hardware/control 不会清空该快照。

输出目录由 `experiment.yaml/recording` 管理。若文件未生成，检查目录权限、`run_id`、输入 topic 和 recorder 状态。
`record_trajectory_tracking` 会在轨迹时长加
`recording/trajectory_tracking/post_record_duration` 后自动落盘；hold 命令的轨迹时长由
`trajectory/planner/hold_command_duration` 决定。

`record_trajectory_tracking` 每次记录生成四个 CSV：

- `desired_trajectory.csv`：Cartesian planner 的期望位姿（`t`、`x`、`y`、`z`、`roll`、`pitch`、`yaw`）。
- `actual_trajectory.csv`：由机器人状态和固定 TCP 标定变换得到的实际 TCP 位姿。
- `tracking_error.csv`：期望位姿减实际位姿的 Cartesian 误差。
- `joint_state_torque.csv`：实际关节状态和力矩数据，包括 `q`、`dq`、`tau_J_d`（命令力矩）和 `tau_J`（测量力矩）。

可用分析器生成汇总和图像：

```bash
conda run -n sim_env python tools/analyze_trajectory_tracking.py <run_dir>
```

分析后可生成 `trajectory_tracking_overview.png`；当记录目录包含
`joint_state_torque.csv` 且绘图库可用时，还可生成 `trajectory_tracking_joints.png`。
overview 图分析 Cartesian 期望、实际和误差。joint 图只展示实际 `q`、`dq` 以及
`tau_J_d`、`tau_J`，不表示 Cartesian planner 的 `q_ref`，也不声称存在关节跟踪误差。

实验结束回位前，必须先停止 Controller 和 `franka_control`：

```bash
tools/reset_home.sh
```

`reset_home` 独占 FCI；若 `franka_control` 仍在运行会连接失败。机器人处于 reflex/error 时先按 Franka 官方流程恢复，回位工具不负责自动清错。
工具会在连接 FCI 前拒绝超出 Panda 固定关节限位或侵入 `1 mrad` 安全余量的
`robot.yaml/home_joint_position`。回位轨迹与自动 FT 标定共用同一套五次平滑规划，
时长已计入 `1.875` 峰值斜率，并逐周期检查控制周期和关节位置命令。

## 8. 构建诊断

```bash
catkin clean -y
catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
catkin build
```

构建失败时先处理最早出现的编译错误，再检查对应 package 的 `CMakeLists.txt` 与 `package.xml`。真机前至少确认 YAML、launch、shell 语法和 Release 构建均通过。

修改 `.msg` 或 `.srv` 字段后必须执行一次完整 `catkin clean -y`。例如安全握手服务使用
`safety_profile_id` / `safety_profile_version`，残留的旧消息头会造成 ROS MD5 不一致，
不能通过只重编译单个 package 解决。
