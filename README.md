# Space Assembly Real

Franka Panda 真机实验仓库，基于 ROS1 Noetic，包含关节位置导纳控制、HPS74B 六维力传感器和实验数据记录。

## Repository Structure

| Package | 职责 |
| --- | --- |
| `space_assembly_msgs` | 控制、轨迹、接触和诊断消息 |
| `space_assembly_common` | 几何、机器人固定配置、ROS 工具和轨迹采样 |
| `space_assembly_control` | 1 kHz `ros_control` 位置导纳控制器和数值合法性检查 |
| `space_assembly_sensor` | HPS74B 驱动、FT 标定和接触力补偿 |
| `space_assembly_runtime` | 规划、命令、记录和 libfranka 独立工具 |
| `space_assembly_bringup` | 5 个 YAML 和 7 个 launch 入口 |

实时控制只位于 `space_assembly_control`。规划、记录、传感器处理和 libfranka 工具均在非实时进程中；正常控制时只有官方 `franka_control` 占用 FCI。

## Configuration

日常实验只维护以下 5 个文件：

| 文件 | 需要修改的场景 |
| --- | --- |
| `config/robot.yaml` | 机器人、TCP、负载或传感器安装发生变化 |
| `config/safety.yaml` | 调整保留的阻抗力矩限幅和轨迹误差诊断阈值 |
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

实验前先查看传感器的读数，看看误差偏离的大不大
```bash
# 打开串口读写权限
sudo chmod 666 /dev/ttyUSB0

# 终端 1：启动 franka_control 并应用 load，不覆盖 Franka 原生碰撞行为
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh
```

假设误差偏离较大，可进行传感器一键标定（标定前关闭其他进程）

```bash
tools/calibrate_ft_joint_poses.sh
```

## Startup

最小导纳链路分三个终端启动：

```bash
# 终端 1：启动 franka_control 并应用 load，不覆盖 Franka 原生碰撞行为
tools/start_hardware.sh

# 终端 2：发布标定补偿后的 attachment wrench
tools/start_ft_contact_publisher.sh

# 终端 3：锁存当前 TCP，并启动传统解耦式导纳
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=se3

# 终端4：发送轨迹
tools/send_trajectory_command.sh
```

导纳控制器启动时锁存当前 TCP 作为静态平衡点，同时订阅
`/space_assembly/control/trajectory` 和 cancel。未收到轨迹时行为与原有静态导纳一致；
收到轨迹后，planner pose/twist 成为时变平衡点，外力只生成相对柔顺偏移。

导纳算法在启动时选择：

```bash
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=decoupled
tools/start_control_stack.sh control_mode:=admittance admittance_algorithm:=se3
```

`decoupled` 为传统六轴解耦式导纳，`se3` 为 SE(3) 导纳。算法只在启动时读取，切换需要停止并重新加载控制器。

传统解耦导纳的无接触轨迹 baseline：

```bash
# 终端 4：记录 planner 期望与实际 attachment 轨迹
tools/record_trajectory_tracking.sh run_id:=admittance_tracking

# 终端 5：沿当前 attachment X 轴用 10 s 移动 10 mm
tools/send_trajectory_command.sh trajectory:=admittance_tracking \
  run_id:=admittance_tracking
```

轨迹点中的 impedance feedforward wrench 不用于导纳；导纳始终使用补偿后的 FT contact wrench。


contact wrench 超过 `fresh_timeout` 后平滑衰减为零，TCP 回到启动平衡点；周期异常或单周期求解失败时保持上一条合法关节位置命令。导纳链路不再叠加 wrench、虚拟状态、任务速度和关节导数裁剪，关节速度/加速度/jerk 交给 Franka `limit_rate`。

## Benchmark

完全对接示教后，读取并人工确认真实 `attachment` 目标位姿：

```bash
tools/capture_benchmark_target.sh
```

完成回位并重新启动 hardware、control 和 FT contact publisher 后，执行一个指定偏置 trial：

```bash
tools/run_benchmark_trial.sh bias_id:=B03 repeat_index:=2
```

当前导纳控制器虽支持 planner 轨迹和 cancel，但不发布 benchmark 依赖的 `ControllerStatus`，暂不运行该流程。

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

```

## Reset Home

```bash
# 停止 franka_control 后，独占 FCI 回位
tools/reset_home.sh
```

## Documentation

- [架构总览](docs/architecture.md)
- [Benchmark 实验设计](docs/benchmark.md)
- [调试与排障](docs/debugging.md)
- [末端六维力传感器标定](docs/ft_sensor_calibration.md)
- [Remote SSH 与 Dev Container](docs/remote_ssh_devcontainer.md)
