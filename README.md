# Space Assembly Real

Franka Panda 真机实验仓库，基于 ROS1 Noetic，包含关节位置导纳控制、HPS74B 六维力传感器和实验数据记录。

## Repository Structure

| Package | 职责 |
| --- | --- |
| `space_assembly_msgs` | 控制、轨迹、接触和诊断消息 |
| `space_assembly_common` | 几何、机器人固定配置、ROS 工具和轨迹采样 |
| `space_assembly_control` | 1 kHz `ros_control` 位置导纳控制器和安全约束 |
| `space_assembly_sensor` | HPS74B 驱动、FT 标定和接触力补偿 |
| `space_assembly_runtime` | 规划、命令、记录和 libfranka 独立工具 |
| `space_assembly_bringup` | 5 个 YAML 和 7 个 launch 入口 |

实时控制只位于 `space_assembly_control`。规划、记录、传感器处理和 libfranka 工具均在非实时进程中；正常控制时只有官方 `franka_control` 占用 FCI。

## Configuration

日常实验只维护以下 5 个文件：

| 文件 | 需要修改的场景 |
| --- | --- |
| `config/robot.yaml` | 机器人、TCP、负载或传感器安装发生变化 |
| `config/safety.yaml` | 经审核后调整软件限幅或 Franka 碰撞阈值 |
| `config/control.yaml` | 调整传统解耦式或 SE(3) 位置导纳参数 |
| `config/experiment.yaml` | 修改轨迹、接触判定、滤波或记录参数 |
| `config/maintenance.yaml` | 修改回位或 FT 标定流程 |

hardware/control 会话使用 `/space_assembly/config/...`；sensor、command、benchmark 和 recorder 入口会从同一 YAML 加载各自的只读快照。这样独立工具不依赖其他 launch 遗留在 ROS 参数服务器中的状态。

## Build

```bash
cp .env.example .env
docker compose build
docker compose up -d
docker exec -it space_assembly_real_dev bash

cd /home/developer/catkin_ws
catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
catkin build
source devel/setup.bash
```

## FT Sensor Calibration

传感器一键标定

```bash
sudo chmod 666 /dev/ttyUSB0
tools/calibrate_ft_joint_poses.sh
```

## Real-Robot Startup

最小导纳链路分三个终端启动：

```bash
# 终端 1：启动 franka_control，并强制应用 load 和完整 collision 数组
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 3：锁存当前 TCP，并启动传统解耦式导纳
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=decoupled
```

最小导纳控制器启动时直接锁存当前 TCP 作为固定平衡点，不订阅 trajectory/cancel，
不启动 planner/watchdog，也不发布 controller status。导纳实验不需要发送 hold 或
trajectory 命令。

导纳算法在启动时选择：

```bash
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=decoupled
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=se3
```

`decoupled` 为传统六轴解耦式导纳，`se3` 为 SE(3) 导纳。算法只在启动时读取，切换需要停止并重新加载控制器。

若位置导纳出现 `communication_constraints_violation` 或位置指令不连续，先不要发送
hold/trajectory，也不要调整导纳参数。保持 hardware 会话运行，在单独终端启动最小位置
接口诊断：

```bash
tools/start_minimal_joint_position_hold.sh
```

该模式只锁存启动瞬间的 `q_d` 并在每个周期重复下发，禁用 planner、watchdog、轨迹、
wrench、SE(3)、IK 和状态发布。它仍不稳定时，问题位于 FCI 网络、宿主机实时调度、
容器权限或 PositionJointInterface 链路；它稳定后才继续测试完整导纳控制器。

位置导纳模式依赖补偿后的接触 wrench，推荐按以下顺序分别启动：

```bash
tools/start_hardware.sh
tools/start_ft_contact_publisher.sh
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=decoupled
```

默认只开放 attachment Z 轴。contact wrench 超过 `fresh_timeout` 后平滑衰减为零，
TCP 回到启动平衡点；周期异常或单周期求解失败时保持上一条合法关节位置命令。

`hardware.launch` 只有在负载和八组碰撞数组全部成功应用后才发布 live safety 状态。控制器会核对机器人身份和 `safety.yaml` 的安全身份；不匹配时拒绝启动。修改 `robot.yaml` 或 `safety.yaml` 后必须停止并重启整套 hardware + control 会话，同时递增相应身份/版本，不能只重载控制器。

## Benchmark

完全对接示教后，读取并人工确认真实 `attachment` 目标位姿：

```bash
tools/capture_benchmark_target.sh
```

完成回位并重新启动 hardware、control 和 FT contact publisher 后，执行一个指定偏置 trial：

```bash
tools/run_benchmark_trial.sh bias_id:=B03 repeat_index:=2
```

当前最小导纳控制器不提供 benchmark 依赖的 planner、controller status 和 cancel，暂不运行该流程。

偏置定义、成功判据、人工中止和完整现场顺序见 [Benchmark 实验设计](docs/benchmark.md)。

## Sensors, Recording, and Maintenance

传感器、记录与命令入口会自行加载所需配置，但运行时 topic 依赖仍需满足：raw 可独立启动，contact 只需要 hardware 的 Franka state，两个 recorder 可提前启动等待数据。

```bash
# FT 原始数据或补偿后的接触力
tools/start_ft_raw_publisher.sh
tools/start_ft_contact_publisher.sh

# 记录
tools/record_trajectory_tracking.sh run_id:=tracking_001
tools/record_experiment.sh run_id:=benchmark_001

# 标定
tools/collect_ft_calibration_sample.sh
tools/solve_ft_calibration.sh
tools/calibrate_ft_joint_poses.sh
```

## Reset Home

```bash
# 停止 franka_control 后，独占 FCI 回位
tools/reset_home.sh
```

`start_ft_contact_publisher.sh` 已包含 raw publisher，不要同时启动两个 FT 入口。`run_benchmark_trial.sh` 已包含接触检测和实验 recorder，也不要同时运行 `record_experiment.sh`。维护工具必须避开 `franka_control` 的 FCI 占用。

FT 补偿标定只有在 `valid`、`approved`、身份和质量指标全部通过时才启用。仓库当前保留的历史标定未经确认，因此接触力发布会按安全策略拒绝启动，直至完成并审核新标定。

## Documentation

- [架构总览](docs/architecture.md)
- [Benchmark 实验设计](docs/benchmark.md)
- [调试与排障](docs/debugging.md)
- [末端六维力传感器标定](docs/ft_sensor_calibration.md)
- [Remote SSH 与 Dev Container](docs/remote_ssh_devcontainer.md)
